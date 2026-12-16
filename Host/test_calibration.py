import unittest
from queue import Queue
from unittest.mock import Mock

from cic_host import adc_reading, adc_settings, calibration, device_error, fit_current
from cic_serial import DeviceError, POINTS, ProtocolError, SerialWorker


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.worker = SerialWorker('mock', Queue())
        self.worker.connection = Mock()

    def test_preview(self):
        self.assertEqual(calibration('1.649', '1.6390'), (16490, 16390, 2036))
        self.assertEqual(calibration('1.65', '1.65')[2], 2048)
        self.assertEqual(calibration('1.6390', '1.6490')[2], 2060)
        for value in ('', '1650', '1.4999', '1.8001', '1.7001', '1.65001', 'NaN'):
            with self.assertRaises(ValueError):
                calibration(value, '1.65')

    def test_round_trip(self):
        for command in ('CAL BEGIN', 'CAL PING', 'CAL END', 'CAL BEGIN', 'CAL SAVE'):
            active = int(command in ('CAL BEGIN', 'CAL PING'))
            args = (16490, 16390) if command == 'CAL SAVE' else ()
            self.worker.buffer.extend(f'CAL {active} 16490 16390 2036\r\n'.encode())
            self.worker._request(command, args)
            self.assertEqual(self.worker.events.get_nowait(), ('CAL', command, 16490, 16390, 2036))
        self.worker.connection.write.assert_called_with(b'CAL SAVE 16490 16390\n')

    def test_models(self):
        readings = [f'{x*.9-1.8:.2f}' for x in POINTS]
        k, b, errors = fit_current(readings, True)
        self.assertEqual((k, b), (900000, -1800))
        self.assertLess(max(map(abs, errors)), 1e-8)
        self.assertEqual(fit_current(readings, False)[:2], (1000000, -1800))
        for bad in ['', 'NaN', '-2', '0', '100']:
            with self.assertRaises(ValueError):
                fit_current([bad, *readings[1:]], True)

    def test_zero_contributes_to_intercept(self):
        self.assertEqual(POINTS, tuple(range(-300, 301, 50)))
        values = list(map(str, POINTS))
        values[6] = '−1.3'
        for slope in (True, False):
            self.assertEqual(fit_current(values, slope)[:2], (1000000, -100))
        values[6] = ''
        with self.assertRaises(ValueError):
            fit_current(values, True)

    def test_adc_fit(self):
        settings = adc_settings(['3890', '3300', '1644', '1'])
        readings = []
        for x in POINTS:
            expected = x * .9 - 1.8
            code = (1644 + expected * 3.89) * 4096 / 3300
            sample = (0, 6144, round(code * 6144), int(code)-1, int(code)+2)
            mv, ua, ripple, reason = adc_reading(sample, settings)
            self.assertFalse(reason)
            self.assertAlmostEqual(ua, expected, places=4)
            self.assertAlmostEqual(mv, expected * 3.89, places=3)
            readings.append(f'{ua:.4f}')
        self.assertEqual(fit_current(readings, True)[:2], (900000, -1800))
        self.assertEqual(fit_current(readings, False)[:2], (1000000, -1800))

    def test_adc_settings_and_clipping(self):
        for r in ('', '0', '-1', 'NaN', 'inf'):
            with self.assertRaises(ValueError):
                adc_settings([r, '3300', '1650', '1'])
        settings = adc_settings(['2000', '3200', '1600', '2'])
        self.assertEqual(adc_reading((1, 6144, 2560*6144, 2558, 2562), settings)[:2], (-200, -100))
        self.assertTrue(adc_reading((0, 6144, 2048*6144, 0, 4095), settings)[3])

    def test_adc_protocol(self):
        for check, mode in enumerate(('RAW', 'CHECK')):
            command = 'CAL FIT ADC ' + mode
            fields = (50, 2048, 1000000, 0, check, 2048, 0, 6144, 2300*6144, 2298, 2302)
            self.worker.buffer.extend(('FITADC ' + ' '.join(map(str, fields)) + '\r\n').encode())
            self.worker._request(command, (50,))
            self.worker.connection.write.assert_called_with(f'{command} 50\n'.encode())
            self.assertEqual(self.worker.events.get_nowait(), ('DC', command, *fields))
        self.worker.buffer.extend(b'FITADC 50 2048 1000000 0 0 2048 0 6144 0 2298 2302\r\n')
        with self.assertRaises(ProtocolError):
            self.worker._request('CAL FIT ADC RAW', (50,))

    def test_dc(self):
        for check, mode in enumerate(('RAW', 'CHECK')):
            for current in POINTS:
                command = 'CAL FIT ' + mode
                self.worker.buffer.extend(f'FIT {current} 2041 900000 -1800 {check} 2036\r\n'.encode())
                self.worker._request(command, (current,))
                self.worker.connection.write.assert_called_with(f'{command} {current}\n'.encode())
                self.assertEqual(self.worker.events.get_nowait(), ('DC', command, current, 2041, 900000, -1800, check, 2036))
        self.worker.buffer.extend(b'FIT 0 2041 900000 -1800 1 2036\r\n')
        self.worker._request('CAL FIT SAVE', (900000, -1800))
        self.worker.connection.write.assert_called_with(b'CAL FIT SAVE 900000 -1800\n')
        self.worker.buffer.extend(b'FIT 100 2036 1000000 0 1 2036\r\n')
        with self.assertRaises(ProtocolError):
            self.worker._request('CAL FIT CHECK', (0,))

    def test_timeout_and_invalid_readback(self):
        self.worker.buffer.extend(b'ERR CAL_OFF\r\n')
        with self.assertRaisesRegex(DeviceError, 'CAL_OFF'):
            self.worker._request('CAL PING', ())
        self.worker.buffer.extend(b'CAL 0 16490 16390 2048\r\n')
        with self.assertRaises(ProtocolError):
            self.worker._request('CAL SAVE', (16490, 16390))

    def test_flash_error(self):
        for command, args in [('CAL SAVE', (16490, 16390)), ('FLASH', (1,) * 14)]:
            if command == 'FLASH':
                self.worker.buffer.extend(b'PARAMS 1\r\n')
            self.worker.buffer.extend(b'ERR FLASH WRITE 16 40\r\n')
            with self.assertRaises(DeviceError) as caught:
                self.worker._request(command, args)
            message = device_error(str(caught.exception))
            self.assertIn('WRITE', message)
            self.assertIn('0x00000010', message)
            self.assertIn('40', message)
