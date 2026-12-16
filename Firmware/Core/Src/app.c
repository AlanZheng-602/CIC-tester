#include "app.h"
#include "bsp.h"
#include "oled.h"
#include "app_fatfs.h"
#include "ff.h"

#include <string.h>

#define PARAM_ADDR      0x0800F000UL  /* reserved in both linker configurations */
#define LEGACY_PARAM_ADDR 0x0801F800UL
#define PARAM_MAGIC     0x43494331UL   /* "CIC1" */
#define PARAM_VERSION   2U

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint16_t version;
    float    area_cm2;
    uint16_t tp_us;
    uint16_t td_us;
    uint16_t ta_us;
    uint16_t freq_hz;
    uint16_t n_pulses;
    int16_t  i_start_ua;
    int16_t  i_step_ua;
    int16_t  i_max_ua;
    int16_t  i_manual_ua;
    int16_t  emc_mv;
    int16_t  ema_mv;
    uint8_t  mode;          /* 0=auto, 1=manual */
    uint8_t  polarity;      /* 0=normal, 1=invert */
    uint8_t  save_raw;
    uint16_t electrode_id;
    uint16_t cal_dac;       /* CH1, units of 100 uV at code 2048 */
    uint16_t cal_ref;       /* CH2, same units */
    int32_t  gain_ppm;
    int32_t  bias_na;
    uint8_t  reserved[2];
    uint16_t crc;
} Params;

typedef struct {
    char     magic[4];
    uint16_t version;
    uint16_t header_len;
    uint32_t fs;
    uint32_t n_samples;
    uint16_t n_events;
    uint16_t tp_us;
    uint16_t td_us;
    uint16_t ta_us;
    uint16_t freq_hz;
    uint16_t n_pulses;
    float    area_cm2;
    float    i_safe_uA;
    int16_t  emc_mv;
    int16_t  ema_mv;
    int16_t  baseline_mv;
    uint16_t dac_ref;
    uint16_t flags;
    uint32_t crc32;
    uint8_t  reserved[14];
} CicHeader;

typedef struct {
    uint32_t sample;
    uint8_t  phase;
    uint8_t  code_hi;
    uint16_t code;
} CicEvent;
#pragma pack(pop)

typedef struct {
    int16_t i_safe_ua;
    int16_t emc_mv;
    int16_t ema_mv;
    int32_t q_nc;
    float   cic_uc_cm2;
} CicResult;

typedef enum {
    PAGE_HOME = 0,
    PAGE_MENU,
    PAGE_PARAM,
    PAGE_EDIT,
    PAGE_RESULT,
    PAGE_PLOT,
    PAGE_ERROR
} AppPage;

#define PARAM_COUNT 11U
#define WIRE_PARAM_COUNT 14U
#define UART_LINE_SIZE 160U
#define UART_READ_SIZE 4096U

static Params     s_params;
static Params     s_saved_params;
static const char *s_flash_stage;
static uint32_t s_flash_detail;
static CicResult  s_result;
static uint16_t   s_adc_buf[CIC_ADC_N];
static int16_t    s_last_trial_ua;

static bool       s_sd_ok;
static FIL        s_file;
static bool       s_file_open;
static CicHeader  s_header;
static uint16_t   s_file_idx;
static uint16_t   s_file_pulses;
static uint16_t   s_next_idx = 1;

static bool       s_running;
static bool       s_start_req;
static bool       s_stop_req;
static bool       s_result_shown;
static uint8_t    s_error;
static uint16_t   s_trial_no;

static AppPage    s_page;
static uint8_t    s_menu_idx;
static uint8_t    s_param_idx;
static uint8_t    s_param_top;
static Params     s_edit_backup;

static bool       s_btn3_prev;
static bool       s_btn3_long_sent;
static uint32_t   s_btn3_t;
static uint32_t   s_last_ui;
static uint32_t   s_last_btn;

static char       s_rx_line[UART_LINE_SIZE];  /* ISR owns the buffer until LF */
static char       s_pending_cmd[UART_LINE_SIZE];
static uint16_t   s_rx_len;
static bool       s_rx_invalid;
static volatile bool s_cmd_ready;

static void ui_running(int16_t i_ua, int16_t emc, int16_t ema, uint16_t n, uint16_t total);
static void service_uart(void);
static bool limit_hit(int16_t emc, int16_t ema);

static uint16_t crc16(const uint8_t *d, uint32_t n)
{
    uint16_t c = 0xFFFFU;
    uint32_t i;
    uint8_t  b;
    for (i = 0; i < n; i++) {
        c ^= (uint16_t)d[i] << 8;
        for (b = 0; b < 8U; b++) {
            c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
        }
    }
    return c;
}

static char *put_str(char *p, const char *s)
{
    while (*s != '\0') {
        *p++ = *s++;
    }
    return p;
}

static char *put_u32(char *p, uint32_t v, uint8_t width, char pad)
{
    char tmp[10];
    uint8_t n = 0;

    do {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U);
    while (n < width) {
        tmp[n++] = pad;
    }
    while (n > 0U) {
        *p++ = tmp[--n];
    }
    return p;
}

static char *put_i32(char *p, int32_t v, uint8_t width, char pad)
{
    if (v < 0) {
        *p++ = '-';
        v = -v;
        if (width > 0U) {
            width--;
        }
    }
    return put_u32(p, (uint32_t)v, width, pad);
}

static void make_cic_path(char *path, uint16_t idx)
{
    char *p = path;
    p = put_str(p, "0:/CIC/CIC");
    p = put_u32(p, idx, 4, '0');
    p = put_str(p, ".BIN");
    *p = '\0';
}

static void uart_fields(const char *tag, const int32_t *values, uint8_t count)
{
    char line[UART_LINE_SIZE];
    char *p = put_str(line, tag);
    uint8_t i;

    for (i = 0; i < count; i++) {
        *p++ = ' ';
        p = put_i32(p, values[i], 0, ' ');
    }
    *p++ = '\r';
    *p++ = '\n';
    (void)BSP_UartWrite(line, (uint16_t)(p - line));
}

static void params_defaults(void)
{
    memset(&s_params, 0, sizeof(s_params));
    s_params.magic        = PARAM_MAGIC;
    s_params.version      = PARAM_VERSION;
    s_params.area_cm2     = 0.001f;
    s_params.tp_us        = 500;
    s_params.td_us        = 100;
    s_params.ta_us        = 500;
    s_params.freq_hz      = 50;
    s_params.n_pulses     = 10;
    s_params.i_start_ua   = 5;
    s_params.i_step_ua    = 5;
    s_params.i_max_ua     = 150;
    s_params.i_manual_ua  = 10;
    s_params.emc_mv       = -600;
    s_params.ema_mv       = 800;
    s_params.mode         = 0;
    s_params.polarity     = 0;
    s_params.save_raw     = 1;
    s_params.electrode_id = 0;
}

static bool params_read(uint32_t address)
{
    const Params *p = (const Params *)address;

    if (p->magic == PARAM_MAGIC && p->version == PARAM_VERSION) {
        uint16_t crc = crc16((const uint8_t *)p, sizeof(Params) - 2U);
        if (crc == p->crc) {
            memcpy(&s_params, p, sizeof(Params));
            return true;
        }
    }
    return false;
}

static bool s_cal_active;
static bool s_cal_dc;
static int16_t s_dc_ua;
static bool s_dc_verify;
static uint16_t s_voltage_mid;
static uint32_t s_cal_tick;

static uint16_t cal_code(int32_t dac, int32_t ref)
{
    if (dac < 15000 || dac > 18000 || ref < 15000 || ref > 18000 ||
        dac - ref > 500 || ref - dac > 500) return 0;
    return (uint16_t)((ref * 2048 + dac / 2) / dac);
}

static bool fit_valid(int32_t gain, int32_t bias)
{
    return gain >= 700000 && gain <= 1300000 && bias >= -30000 && bias <= 30000;
}

static int32_t fit_codes(int32_t na)
{
    float codes = (float)na * CIC_RSENSE_OHM * 4096.0f / (CIC_DAC_RANGE_MV * (float)s_params.gain_ppm);
    return (int32_t)(codes + (codes < 0 ? -0.5f : 0.5f));
}

static void apply_fit(int32_t gain, int32_t bias)
{
    s_params.gain_ppm = gain;
    s_params.bias_na = bias;
    cic_mid_code = (uint16_t)(s_voltage_mid + fit_codes(-bias));
}

void App_LoadCalibration(void)
{
    if (!params_read(PARAM_ADDR) && !params_read(LEGACY_PARAM_ADDR)) params_defaults();
    cic_mid_code = cal_code(s_params.cal_dac, s_params.cal_ref);
    if (!cic_mid_code) {
        s_params.cal_dac = CIC_DAC_STATIC_MV * 10U;
        s_params.cal_ref = CIC_REF_STATIC_MV * 10U;
        cic_mid_code = CIC_DEFAULT_MID_CODE;
    }
    s_voltage_mid = cic_mid_code;
    if (!fit_valid(s_params.gain_ppm, s_params.bias_na)) apply_fit(1000000, 0);
    else apply_fit(s_params.gain_ppm, s_params.bias_na);
    s_saved_params = s_params;
}

static bool params_write(Params candidate)
{
    uint64_t blob[8];
    FLASH_EraseInitTypeDef er = {0};
    uint32_t page_error = 0;
    uint32_t flash_offset = PARAM_ADDR - FLASH_BASE;
    uint32_t page_size = FLASH_PAGE_SIZE;
    uint32_t i;
    bool ok;

    s_flash_stage = "SIZE";
    s_flash_detail = sizeof(Params);
    candidate.crc = crc16((const uint8_t *)&candidate, sizeof(Params) - 2U);
    if (sizeof(Params) > sizeof(blob)) {
        return false;
    }
    memset(blob, 0, sizeof(blob));
    memcpy(blob, &candidate, sizeof(Params));

    if (HAL_FLASH_Unlock() != HAL_OK) {
        s_flash_stage = "UNLOCK";
        s_flash_detail = FLASH->SR;
        return false;
    }
    er.TypeErase = FLASH_TYPEERASE_PAGES;
    er.Banks     = FLASH_BANK_1;
#if defined(FLASH_OPTR_DBANK)
    if ((FLASH->OPTR & FLASH_OPTR_DBANK) != 0U) {
        /* The reserved page is in the low address window even on 128 KiB parts. */
        if ((SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE) != 0U) er.Banks = FLASH_BANK_2;
    } else {
        page_size = FLASH_PAGE_SIZE_128_BITS;
    }
#endif
    er.Page      = flash_offset / page_size;
    er.NbPages   = 1;
    s_flash_stage = "ERASE";
    s_flash_detail = er.Page;
    ok = HAL_FLASHEx_Erase(&er, &page_error) == HAL_OK;
    for (i = 0; ok && i < sizeof(blob); i++) {
        if (((const volatile uint8_t *)PARAM_ADDR)[i] != 0xFFU) {
            s_flash_stage = "BLANK";
            s_flash_detail = i;
            ok = false;
        }
    }
    for (i = 0; ok && i < 8U; i++) {
        s_flash_stage = "WRITE";
        s_flash_detail = i * 8U;
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                               PARAM_ADDR + i * 8U, blob[i]) == HAL_OK;
    }
    HAL_FLASH_Lock();
    if (!ok) return false;
    for (i = 0; i < sizeof(Params); i++) {
        if (((const volatile uint8_t *)PARAM_ADDR)[i] != ((const uint8_t *)blob)[i]) {
            s_flash_stage = "VERIFY";
            s_flash_detail = i;
            return false;
        }
    }
    s_saved_params = candidate;
    return true;
}

static bool params_save(void)
{
    return params_write(s_params);
}

static void flash_error(void)
{
    int32_t values[2];
    char tag[32];
    char *end = put_str(tag, "ERR FLASH ");
    end = put_str(end, s_flash_stage);
    *end = '\0';
    values[0] = (int32_t)HAL_FLASH_GetError();
    values[1] = (int32_t)s_flash_detail;
    uart_fields(tag, values, 2);
}

static bool storage_init(void)
{
    FRESULT fr;

    fr = f_mount(&USERFatFs, USERPath, 1);
    if (fr != FR_OK) {
        s_sd_ok = false;
        return false;
    }
    fr = f_mkdir("0:/CIC");
    s_sd_ok = (fr == FR_OK || fr == FR_EXIST);
    return s_sd_ok;
}

static uint16_t storage_next_index(void)
{
    char path[40];
    FILINFO fi;

    uint16_t attempts;
    for (attempts = 0; attempts < 9999U; attempts++) {
        uint16_t idx = s_next_idx++;
        FRESULT fr;
        if (s_next_idx == 10000U) s_next_idx = 1;
        make_cic_path(path, idx);
        fr = f_stat(path, &fi);
        if (fr == FR_NO_FILE) return idx;
        if (fr != FR_OK) break;
    }
    return 0;
}

static bool storage_write(const void *data, UINT length)
{
    UINT bw;
    return f_write(&s_file, data, length, &bw) == FR_OK && bw == length;
}

static void storage_discard(void)
{
    char path[40];
    (void)f_close(&s_file);
    make_cic_path(path, s_file_idx);
    (void)f_unlink(path);
    s_file_open = false;
}

static void storage_begin(int16_t i_ua)
{
    char path[40];
    s_file_pulses = 0;
    if (!s_sd_ok) return;
    s_file_idx = storage_next_index();
    if (s_file_idx == 0U) return;
    make_cic_path(path, s_file_idx);
    if (f_open(&s_file, path, FA_CREATE_NEW | FA_WRITE) != FR_OK) return;

    memset(&s_header, 0, sizeof(s_header));
    memcpy(s_header.magic, "CIC1", 4);
    s_header.version    = 1;
    s_header.header_len = (uint16_t)sizeof(CicHeader);
    s_header.fs         = 1000000UL;
    s_header.tp_us      = s_params.tp_us;
    s_header.td_us      = s_params.td_us;
    s_header.ta_us      = s_params.ta_us;
    s_header.freq_hz    = s_params.freq_hz;
    s_header.area_cm2   = s_params.area_cm2;
    s_header.i_safe_uA  = (float)i_ua;
    s_header.emc_mv     = s_params.emc_mv;
    s_header.ema_mv     = s_params.ema_mv;
    s_header.dac_ref    = CIC_DAC_MID_CODE;
    s_header.flags      = 2U | (s_params.save_raw ? 1U : 0U); /* bit 1: 2 kOhm */
    s_file_open = true;
    if (!storage_write(&s_header, sizeof(s_header))) storage_discard();
}

static void storage_pulse(const uint16_t *buf, uint32_t n,
                          uint16_t cath_code, uint16_t anod_code)
{
    CicEvent ev[4];
    uint32_t t0 = CIC_ADC_PRETRIG;
    uint32_t t1 = t0 + s_params.tp_us;
    uint32_t t2 = t1 + s_params.td_us;
    uint32_t t3 = t2 + s_params.ta_us;

    if (!s_file_open) {
        return;
    }

    ev[0].sample = t0; ev[0].phase = 1; ev[0].code_hi = (uint8_t)(cath_code >> 8); ev[0].code = cath_code;
    ev[1].sample = t1; ev[1].phase = 2; ev[1].code_hi = 0; ev[1].code = CIC_DAC_MID_CODE;
    ev[2].sample = t2; ev[2].phase = 3; ev[2].code_hi = (uint8_t)(anod_code >> 8); ev[2].code = anod_code;
    ev[3].sample = t3; ev[3].phase = 4; ev[3].code_hi = 0; ev[3].code = CIC_DAC_MID_CODE;

    if (!storage_write(ev, sizeof(ev)) ||
        (s_params.save_raw != 0U && !storage_write(buf, (UINT)(n * 2U)))) {
        storage_discard();
    } else {
        s_file_pulses++;
    }
}

static uint16_t storage_end(int16_t baseline)
{
    if (!s_file_open) return 0;
    s_header.n_pulses = s_file_pulses;
    s_header.n_events = (uint16_t)(s_file_pulses * 4U);
    s_header.n_samples = s_params.save_raw ? ((uint32_t)s_file_pulses * CIC_ADC_N) : 0U;
    s_header.baseline_mv = baseline;
    if (s_file_pulses == 0U || f_lseek(&s_file, 0) != FR_OK ||
        !storage_write(&s_header, sizeof(s_header)) || f_sync(&s_file) != FR_OK) {
        storage_discard();
        return 0;
    }
    s_file_open = false;
    return f_close(&s_file) == FR_OK ? s_file_idx : 0U;
}

static int16_t adc_mv(uint16_t code)
{
    int32_t mv = ((int32_t)code * 3300) / 4096 - 1650;
    if (mv > 32767)  mv = 32767;
    if (mv < -32768) mv = -32768;
    return (int16_t)mv;
}

static void analyze_wave(int16_t *emc, int16_t *ema, int16_t *baseline)
{
    int32_t sum = 0;
    uint32_t i;
    uint32_t c0 = CIC_ADC_PRETRIG;
    uint32_t c1 = c0 + s_params.tp_us;
    uint32_t a0 = c1 + s_params.td_us;
    uint32_t a1 = a0 + s_params.ta_us;
    int16_t  base;
    int16_t  vmin, vmax;

    for (i = 0; i < 800U; i++) {
        sum += adc_mv(s_adc_buf[i]);
    }
    base = (int16_t)(sum / 800);

    if (c1 >= CIC_ADC_N) c1 = CIC_ADC_N - 1U;
    if (a0 >= CIC_ADC_N) a0 = CIC_ADC_N - 1U;
    if (a1 >= CIC_ADC_N) a1 = CIC_ADC_N - 1U;

    vmin = s_params.polarity ? (int16_t)-base : base;
    vmax = vmin;
    for (i = c0; i <= c1; i++) {
        int16_t v = adc_mv(s_adc_buf[i]);
        if (s_params.polarity) v = (int16_t)-v;
        if (v < vmin) vmin = v;
    }
    for (i = a0; i <= a1; i++) {
        int16_t v = adc_mv(s_adc_buf[i]);
        if (s_params.polarity) v = (int16_t)-v;
        if (v > vmax) vmax = v;
    }
    *emc = vmin;
    *ema = vmax;
    *baseline = base;
}

static bool run_stopped(void)
{
    service_uart();
    if (BSP_Button(2)) s_stop_req = true;
    return s_stop_req;
}

static int32_t current_offset(int16_t i_ua)
{
    return ((int32_t)i_ua * (CIC_RSENSE_OHM / 1000) * 4096) / CIC_DAC_RANGE_MV;
}

static int32_t fitted_offset(int16_t ua)
{
    return s_params.gain_ppm == 1000000 ? current_offset(ua) : fit_codes(ua * 1000);
}

static int run_trial(int16_t i_ua, uint16_t n_pulses,
                     int16_t *emc_out, int16_t *ema_out)
{
    /* i_ua times resistance in kOhm gives the DAC offset in mV. */
    int32_t off = fitted_offset(i_ua);
    uint16_t cath = (uint16_t)(CIC_DAC_MID_CODE - off);
    uint16_t anod = (uint16_t)(CIC_DAC_MID_CODE + off);
    uint32_t k;
    int32_t sum_c = 0;
    int32_t sum_a = 0;
    int32_t sum_base = 0;
    uint16_t valid = 0;
    uint32_t period = (1000U + s_params.freq_hz / 2U) / (s_params.freq_hz ? s_params.freq_hz : 50U);
    uint32_t last_update = 0;
    uint16_t file_idx;
    int32_t fields[7];

    if (run_stopped()) return -1;
    if (off > current_offset(CIC_I_MAX_UA) || cath < 249U || anod > 3847U) {
        s_error = 4;
        return -1;
    }
    s_trial_no++;
    s_last_trial_ua = i_ua;
    if (period < 10U) period = 10U;
    storage_begin(i_ua);

    for (k = 0; k < n_pulses; k++) {
        uint32_t pulse_start;
        uint32_t t0;
        int16_t emc, ema, base;

        if (run_stopped()) break;
        pulse_start = BSP_Millis();

        BSP_SetAnodalCode(anod);
        BSP_SetDacCode(CIC_DAC_MID_CODE);
        BSP_StartAdcDma(s_adc_buf, CIC_ADC_N);
        t0 = BSP_Millis();
        while (!BSP_AdcError() && BSP_AdcCount() < CIC_ADC_PRETRIG && (BSP_Millis() - t0) < 5U) { }
        if (BSP_AdcError() || BSP_AdcCount() < CIC_ADC_PRETRIG) {
            BSP_StopAdcDma();
            s_error = 2;
            break;
        }
        BSP_SetCathodalCode(cath);
        BSP_PulseSequence(s_params.tp_us, s_params.td_us, s_params.ta_us);

        t0 = BSP_Millis();
        while (!BSP_AdcDone() && !BSP_AdcError() && (BSP_Millis() - t0) < 50U) { }
        BSP_StopAdcDma();

        if (!BSP_AdcError() && BSP_AdcDone()) {
            analyze_wave(&emc, &ema, &base);
            if (base <= -1500 || base >= 1500) {
                s_error = 3;
            }
            sum_c += emc;
            sum_a += ema;
            sum_base += base;
            valid++;
            storage_pulse(s_adc_buf, CIC_ADC_N, cath, anod);
            if (k == 0U || k + 1U == n_pulses || BSP_Millis() - last_update >= 150U) {
                if (s_trial_no == 1U || BSP_Millis() - s_last_ui >= 150U) {
                    ui_running(i_ua, emc, ema, (uint16_t)(k + 1U), n_pulses);
                    s_last_ui = BSP_Millis();
                }
                fields[0] = s_trial_no;
                fields[1] = i_ua;
                fields[2] = (int32_t)(k + 1U);
                fields[3] = n_pulses;
                fields[4] = emc;
                fields[5] = ema;
                uart_fields("PROG", fields, 6);
                last_update = BSP_Millis();
            }
        } else {
            s_error = 2;
        }

        if (s_error != 0U) break;
        while (BSP_Millis() - pulse_start < period && !run_stopped()) {
            /* Maintain the nominal pulse period while accepting STOP. */
        }
    }

    file_idx = storage_end(valid ? (int16_t)(sum_base / (int32_t)valid) : 0);
    *emc_out = valid ? (int16_t)(sum_c / (int32_t)valid) : 0;
    *ema_out = valid ? (int16_t)(sum_a / (int32_t)valid) : 0;
    fields[0] = s_trial_no;
    fields[1] = file_idx;
    fields[2] = i_ua;
    fields[3] = valid;
    fields[4] = *emc_out;
    fields[5] = *ema_out;
    fields[6] = valid && limit_hit(*emc_out, *ema_out);
    uart_fields("TRIAL", fields, 7);
    return (valid == n_pulses && s_error == 0U && !s_stop_req) ? 0 : -1;
}

static void set_result(int16_t i_ua, int16_t emc, int16_t ema)
{
    s_result.i_safe_ua = i_ua;
    s_result.emc_mv = emc;
    s_result.ema_mv = ema;
    s_result.q_nc = ((int32_t)i_ua * s_params.tp_us) / 1000;
    s_result.cic_uc_cm2 = (s_params.area_cm2 > 0.0f)
                        ? ((float)s_result.q_nc / 1000.0f / s_params.area_cm2)
                        : 0.0f;
}

static bool limit_hit(int16_t emc, int16_t ema)
{
    return (emc <= s_params.emc_mv) || (ema >= s_params.ema_mv);
}

static void run_manual(void)
{
    int16_t emc = 0;
    int16_t ema = 0;
    int16_t i = s_params.i_manual_ua;

    if (i < 1) i = 1;
    if (i > CIC_I_MAX_UA) i = CIC_I_MAX_UA;

    if (run_trial(i, s_params.n_pulses, &emc, &ema) == 0) {
        set_result(i, emc, ema);
    }
}

static void run_search(void)
{
    int16_t i;
    int16_t last_good = 0;
    int16_t hi = 0;
    int16_t emc = 0;
    int16_t ema = 0;
    int16_t good_emc = s_params.emc_mv;
    int16_t good_ema = s_params.ema_mv;
    bool found = false;
    bool any_valid = false;
    uint16_t step = (s_params.i_step_ua > 0) ? (uint16_t)s_params.i_step_ua : 5U;
    int16_t start = (s_params.i_start_ua > 0) ? s_params.i_start_ua : 5;
    int16_t imax = s_params.i_max_ua;

    if (imax > CIC_I_MAX_UA) imax = CIC_I_MAX_UA;
    if (start > imax) start = imax;

    for (i = start; ; i = (int16_t)(i + (int16_t)step)) {
        if (i > imax) i = imax;
        if (run_trial(i, s_params.n_pulses, &emc, &ema) != 0) break;
        any_valid = true;
        if (limit_hit(emc, ema)) {
            hi = i;
            found = true;
            break;
        }
        last_good = i;
        good_emc = emc;
        good_ema = ema;
        if (i >= imax) break;
    }

    if (!any_valid) {
        s_result.i_safe_ua = 0;
        s_result.emc_mv = 0;
        s_result.ema_mv = 0;
        s_result.q_nc = 0;
        s_result.cic_uc_cm2 = 0.0f;
        return;
    }

    if (found && hi > 0) {
        int16_t lo = last_good;
        uint8_t n;
        for (n = 0; n < 4U; n++) {
            int16_t mid = (int16_t)((lo + hi) / 2);
            if (mid <= lo || mid >= hi) {
                break;
            }
            if (run_trial(mid, s_params.n_pulses, &emc, &ema) == 0) {
                any_valid = true;
                if (limit_hit(emc, ema)) {
                    hi = mid;
                } else {
                    lo = mid;
                    good_emc = emc;
                    good_ema = ema;
                }
            } else {
                break;
            }
            if (s_error != 0U) {
                break;
            }
        }
        last_good = lo;
    }

    set_result(last_good, good_emc, good_ema);
}

static void uart_send(const char *s)
{
    BSP_UartSend(s);
}

static const struct {
    const char *name;
    int32_t min, max;
} s_limits[WIRE_PARAM_COUNT] = {
    {"AREA", 1, 1000000}, {"TP", 50, 2000}, {"TD", 0, 1000}, {"N", 1, 100},
    {"ISTART", 1, CIC_I_MAX_UA}, {"ISTEP", 1, 50}, {"IMAX", 10, CIC_I_MAX_UA},
    {"IMAN", 1, CIC_I_MAX_UA}, {"EMC", -1000, 0}, {"EMA", 0, 1500}, {"MODE", 0, 1},
    {"FREQ", 1, 100}, {"POL", 0, 1}, {"RAW", 0, 1}
};

static int32_t param_get(uint8_t i)
{
    switch (i) {
    case 0: return (int32_t)(s_params.area_cm2 * 100000.0f + 0.5f);  /* 0.001 mm2 units */
    case 1: return s_params.tp_us;
    case 2: return s_params.td_us;
    case 3: return s_params.n_pulses;
    case 4: return s_params.i_start_ua;
    case 5: return s_params.i_step_ua;
    case 6: return s_params.i_max_ua;
    case 7: return s_params.i_manual_ua;
    case 8: return s_params.emc_mv;
    case 9: return s_params.ema_mv;
    case 10: return s_params.mode;
    case 11: return s_params.freq_hz;
    case 12: return s_params.polarity;
    default: return s_params.save_raw;
    }
}

static void param_assign(uint8_t i, int32_t v)
{
    switch (i) {
    case 0:
        s_params.area_cm2 = (float)v / 100000.0f;
        break;
    case 1:
        s_params.tp_us = (uint16_t)v;
        s_params.ta_us = s_params.tp_us;
        break;
    case 2: s_params.td_us = (uint16_t)v; break;
    case 3: s_params.n_pulses = (uint16_t)v; break;
    case 4: s_params.i_start_ua = (int16_t)v; break;
    case 5: s_params.i_step_ua = (int16_t)v; break;
    case 6: s_params.i_max_ua = (int16_t)v; break;
    case 7: s_params.i_manual_ua = (int16_t)v; break;
    case 8: s_params.emc_mv = (int16_t)v; break;
    case 9: s_params.ema_mv = (int16_t)v; break;
    case 10: s_params.mode = (uint8_t)v; break;
    case 11: s_params.freq_hz = (uint16_t)v; break;
    case 12: s_params.polarity = (uint8_t)v; break;
    case 13: s_params.save_raw = (uint8_t)v; break;
    }
}

static void param_set(uint8_t i, int32_t delta)
{
    int32_t v = param_get(i) + delta;
    if (i == 10U) v = !s_params.mode;
    if (v < s_limits[i].min) v = s_limits[i].min;
    if (v > s_limits[i].max) v = s_limits[i].max;
    param_assign(i, v);
}

static int32_t param_step(uint8_t i)
{
    switch (i) {
    case 0: return 1;
    case 1: return 10;
    case 2: return 10;
    case 3: return 1;
    case 4: return 1;
    case 5: return 1;
    case 6: return 5;
    case 7: return 1;
    case 8: return 10;
    case 9: return 10;
    default: return 1;
    }
}
static char *param_value_append(char *p, uint8_t i)
{
    int32_t v = param_get(i);

    switch (i) {
    case 0: {
        uint32_t whole = (uint32_t)(v / 1000);
        uint32_t frac = (uint32_t)(v % 1000);
        p = put_u32(p, whole, 0, ' ');
        p = put_str(p, ".");
        p = put_u32(p, frac, 3, '0');
        p = put_str(p, "MM2");
        break;
    }
    case 1:
    case 2:
        p = put_u32(p, (uint32_t)v, 0, ' ');
        p = put_str(p, "US");
        break;
    case 3:
        p = put_u32(p, (uint32_t)v, 0, ' ');
        break;
    case 4:
    case 5:
    case 6:
    case 7:
        p = put_i32(p, v, 0, ' ');
        p = put_str(p, "UA");
        break;
    case 8:
    case 9:
        p = put_i32(p, v, 0, ' ');
        p = put_str(p, "MV");
        break;
    default:
        p = put_str(p, v ? "MAN" : "AUTO");
        break;
    }
    return p;
}

static void param_line(uint8_t i, char *b)
{
    char *p = put_str(b, s_limits[i].name);
    p = put_str(p, " ");
    p = param_value_append(p, i);
    *p = '\0';
}

static void ui_menu(void)
{
    static const char *items[4] = {"START TEST", "PARAMETERS", "SAVE PARAM", "BACK"};
    uint8_t i;

    OLED_Clear();
    OLED_ShowString(0, 0, "MENU");
    for (i = 0; i < 4U; i++) {
        OLED_ShowString(0, (uint8_t)(12U + i * 12U), (i == s_menu_idx) ? ">" : " ");
        OLED_ShowString(6, (uint8_t)(12U + i * 12U), items[i]);
    }
    OLED_Refresh();
}

static void ui_param_list(void)
{
    char b[24];
    uint8_t row;

    s_param_top = (uint8_t)((s_param_idx / 4U) * 4U);
    OLED_Clear();
    OLED_ShowString(0, 0, "PARAMETERS");
    for (row = 0; row < 4U; row++) {
        uint8_t idx = (uint8_t)(s_param_top + row);
        uint8_t y = (uint8_t)(12U + row * 12U);
        if (idx >= PARAM_COUNT) {
            break;
        }
        OLED_ShowString(0, y, (idx == s_param_idx) ? ">" : " ");
        param_line(idx, b);
        OLED_ShowString(6, y, b);
    }
    OLED_Refresh();
}

static void ui_param_edit(void)
{
    char b[24];
    char *p;

    OLED_Clear();
    p = put_str(b, "EDIT ");
    p = put_str(p, s_limits[s_param_idx].name);
    *p = '\0';
    OLED_ShowString(0, 0, b);

    p = param_value_append(b, s_param_idx);
    *p = '\0';
    OLED_ShowString(0, 16, b);
    OLED_ShowString(0, 32, "BTN1/2 ADJUST");
    OLED_ShowString(0, 44, "OK=SAVE");
    OLED_ShowString(0, 54, "HOLD=CANCEL");
    OLED_Refresh();
}

static void ui_home(void)
{
    char b[24];
    char *p;

    OLED_Clear();
    OLED_ShowString(0, 0, "CIC TESTER");

    p = put_str(b, (s_params.mode != 0U) ? "IMAN=" : "IMAX=");
    p = put_i32(p, (s_params.mode != 0U) ? s_params.i_manual_ua : s_params.i_max_ua, 3, ' ');
    p = put_str(p, "UA");
    *p = '\0';
    OLED_ShowString(0, 8, b);

    p = put_str(b, "TP=");
    p = put_i32(p, s_params.tp_us, 4, ' ');
    p = put_str(p, "US");
    *p = '\0';
    OLED_ShowString(0, 16, b);
    OLED_ShowString(0, 24, "OK=START");
    OLED_ShowString(0, 32, "HOLD=MENU");
    OLED_ShowString(0, 48, s_sd_ok ? "SD OK" : "NO SD");
    OLED_Refresh();
}

static void ui_running(int16_t i_ua, int16_t emc, int16_t ema, uint16_t n, uint16_t total)
{
    char b[24];
    char *p;

    OLED_Clear();
    p = put_str(b, "RUN I=");
    p = put_i32(p, i_ua, 3, ' ');
    p = put_str(p, "UA");
    *p = '\0';
    OLED_ShowString(0, 0, b);

    p = put_str(b, "EMC=");
    p = put_i32(p, emc, 4, ' ');
    p = put_str(p, "mV");
    *p = '\0';
    OLED_ShowString(0, 12, b);

    p = put_str(b, "EMA=");
    p = put_i32(p, ema, 4, ' ');
    p = put_str(p, "mV");
    *p = '\0';
    OLED_ShowString(0, 24, b);

    p = put_str(b, "PULSE ");
    p = put_u32(p, n, 0, ' ');
    p = put_str(p, "/");
    p = put_u32(p, total, 0, ' ');
    *p = '\0';
    OLED_ShowString(0, 36, b);
    OLED_Refresh();
}

static void ui_result(void)
{
    char b[24];
    char *p;

    OLED_Clear();
    p = put_str(b, "I=");
    p = put_i32(p, s_result.i_safe_ua, 3, ' ');
    p = put_str(p, "UA");
    *p = '\0';
    OLED_ShowString(0, 0, b);

    p = put_str(b, "CIC=");
    p = put_i32(p, (int32_t)(s_result.cic_uc_cm2 + 0.5f), 0, ' ');
    p = put_str(p, "UC/CM2");
    *p = '\0';
    OLED_ShowString(0, 12, b);

    p = put_str(b, "Q=");
    p = put_i32(p, s_result.q_nc, 0, ' ');
    p = put_str(p, "NC");
    *p = '\0';
    OLED_ShowString(0, 24, b);

    p = put_str(b, "EMC=");
    p = put_i32(p, s_result.emc_mv, 4, ' ');
    p = put_str(p, "mV");
    *p = '\0';
    OLED_ShowString(0, 36, b);

    p = put_str(b, "EMA=");
    p = put_i32(p, s_result.ema_mv, 4, ' ');
    p = put_str(p, "mV");
    *p = '\0';
    OLED_ShowString(0, 48, b);
    OLED_ShowString(0, 56, "OK=PLOT");
    OLED_Refresh();
}

/* 结果页按 OK 后显示的简图：用最后一次采样的缓冲画电压波形。
 * 横轴：预触发 + 三相 + 0.5 ms 尾部，纵轴：自动量程的 mV。
 * 虚线是 phase 1..4 的边界，底部显示该次脉冲的电流。 */
static void ui_plot(void)
{
    char b[24];
    char *p;
    const uint8_t x0 = 8, x1 = 127, y0 = 12, y1 = 50;
    int16_t vmin = 32767, vmax = -32768;
    int32_t mv;
    uint16_t i;
    uint8_t x, y;
    uint32_t marks[4];
    uint8_t m;
    uint16_t plot_n = (uint16_t)(CIC_ADC_PRETRIG + s_params.tp_us +
                                 s_params.td_us + s_params.ta_us + 500U);

    if (plot_n > CIC_ADC_N) {
        plot_n = CIC_ADC_N;
    }

    for (i = 0; i < plot_n; i++) {
        mv = adc_mv(s_adc_buf[i]);
        if (mv < vmin) vmin = (int16_t)mv;
        if (mv > vmax) vmax = (int16_t)mv;
    }
    if (vmin > vmax) {
        vmin = -100;
        vmax = 100;
    }
    if ((int32_t)vmax - vmin < 200) {
        int16_t mid = (int16_t)(((int32_t)vmin + vmax) / 2);
        vmin = (int16_t)(mid - 100);
        vmax = (int16_t)(mid + 100);
    }
    vmin = (int16_t)(vmin - 40);
    vmax = (int16_t)(vmax + 40);

    OLED_Clear();
    OLED_ShowString(0, 0, "RESULT PLOT");

    /* 坐标轴 */
    OLED_DrawLine(x0, y0, x0, y1);
    OLED_DrawLine(x0, y1, x1, y1);

    /* 0 mV 虚线 */
    if (vmin < 0 && vmax > 0) {
        y = (uint8_t)(y1 - ((int32_t)(0 - vmin) * (y1 - y0)) / (vmax - vmin));
        for (x = x0; x <= x1; x += 2) {
            OLED_DrawPixel(x, y, 1);
        }
    }

    /* phase 1..4 边界 */
    marks[0] = CIC_ADC_PRETRIG;
    marks[1] = marks[0] + s_params.tp_us;
    marks[2] = marks[1] + s_params.td_us;
    marks[3] = marks[2] + s_params.ta_us;
    for (m = 0; m < 4U; m++) {
        if (marks[m] >= plot_n) {
            continue;
        }
        x = (uint8_t)(x0 + (marks[m] * (x1 - x0)) / plot_n);
        for (y = y0; y <= y1; y = (uint8_t)(y + 4U)) {
            OLED_DrawPixel(x, y, 1);
        }
    }

    /* 每个像素列画该列的 min/max，形成波形包络 */
    for (x = (uint8_t)(x0 + 1U); x <= x1; x++) {
        uint32_t s0 = (uint32_t)(x - x0 - 1U) * plot_n / (x1 - x0);
        uint32_t s1 = (uint32_t)(x - x0) * plot_n / (x1 - x0);
        int16_t lo = 32767, hi = -32768;
        uint8_t ya, yb;

        if (s1 > plot_n) {
            s1 = plot_n;
        }
        for (i = (uint16_t)s0; i < (uint16_t)s1; i++) {
            mv = adc_mv(s_adc_buf[i]);
            if (mv < lo) lo = (int16_t)mv;
            if (mv > hi) hi = (int16_t)mv;
        }
        if (hi < lo) {
            continue;
        }
        yb = (uint8_t)(y1 - ((int32_t)(hi - vmin) * (y1 - y0)) / (vmax - vmin));
        ya = (uint8_t)(y1 - ((int32_t)(lo - vmin) * (y1 - y0)) / (vmax - vmin));
        if (ya < y0) ya = y0;
        if (yb < y0) yb = y0;
        if (ya > y1) ya = y1;
        if (yb > y1) yb = y1;
        if (ya > yb) {
            uint8_t t = ya;
            ya = yb;
            yb = t;
        }
        OLED_DrawLine(x, ya, x, yb);
    }

    p = put_str(b, "I=");
    p = put_i32(p, s_last_trial_ua, 0, ' ');
    p = put_str(p, "UA");
    *p = '\0';
    OLED_ShowString(0, 54, b);
    OLED_ShowString(78, 54, "OK=HOME");
    OLED_Refresh();
}

static void ui_error(uint8_t code)
{
    char b[24];
    char *p;

    OLED_Clear();
    p = put_str(b, "ERROR E0");
    p = put_u32(p, code, 1, '0');
    *p = '\0';
    OLED_ShowString(0, 0, b);
    if (code == 1U) {
        OLED_ShowString(0, 16, "SD NOT READY");
    } else if (code == 2U) {
        OLED_ShowString(0, 16, "ADC TIMEOUT");
    } else if (code == 3U) {
        OLED_ShowString(0, 16, "OCP/COMPLIANCE");
    } else {
        OLED_ShowString(0, 16, "SYSTEM FAULT");
    }
    OLED_ShowString(0, 40, "OK=HOME");
    OLED_Refresh();
}

static bool read_number(const char **text, int32_t *out, bool area)
{
    const char *p = *text;
    int32_t v = 0;
    bool negative;
    uint8_t digits = 0;

    while (*p == ' ') p++;
    negative = (*p == '-');
    if (negative) p++;
    if (*p < '0' || *p > '9') return false;
    while (*p >= '0' && *p <= '9') {
        if (v > 200000 || (area && v > 1000)) return false;
        v = v * 10 + (*p++ - '0');
    }
    if (area) {
        if (*p == '.') {
            p++;
            while (*p >= '0' && *p <= '9') {
                if (++digits > 3U) return false;
                v = v * 10 + (*p++ - '0');
            }
        }
        while (digits++ < 3U) v *= 10;
    }
    if (*p != ' ' && *p != '\0') return false;
    *text = p;
    *out = negative ? -v : v;
    return true;
}

static bool apply_config(const char *p)
{
    int32_t values[WIRE_PARAM_COUNT];
    uint8_t i;
    for (i = 0; i < WIRE_PARAM_COUNT; i++) {
        if (!read_number(&p, &values[i], false) ||
            values[i] < s_limits[i].min || values[i] > s_limits[i].max) return false;
    }
    if (*p != '\0') return false;
    for (i = 0; i < WIRE_PARAM_COUNT; i++) param_assign(i, values[i]);
    return true;
}

static void uart_params(const char *tag)
{
    int32_t values[WIRE_PARAM_COUNT + 1U];
    uint8_t i;
    values[0] = s_sd_ok;
    for (i = 0; i < WIRE_PARAM_COUNT; i++) values[i + 1U] = param_get(i);
    uart_fields(tag, values, WIRE_PARAM_COUNT + 1U);
}

static uint32_t block_crc32(const uint8_t *data, UINT size)
{
    uint32_t crc = 0xFFFFFFFFUL;
    while (size-- != 0U) {
        uint8_t bit;
        crc ^= *data++;
        for (bit = 0; bit < 8U; bit++) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static void uart_read_file(const char *args)
{
    static uint8_t data[UART_READ_SIZE];
    int32_t id, offset;
    uint32_t size;
    UINT got = 0, want;
    bool ok;
    char path[40], line[80];
    char *p;

    if (!read_number(&args, &id, false) || !read_number(&args, &offset, false) ||
        *args != '\0' || id < 1 || id > 9999 || offset < 0) {
        uart_send("ERR READ_ARGS\r\n");
        return;
    }
    make_cic_path(path, (uint16_t)id);
    if ((!s_sd_ok && !storage_init()) || f_open(&s_file, path, FA_READ) != FR_OK) {
        uart_send("ERR FILE\r\n");
        return;
    }
    size = (uint32_t)f_size(&s_file);
    if ((uint32_t)offset >= size) {
        (void)f_close(&s_file);
        uart_send("ERR OFFSET\r\n");
        return;
    }
    want = (size - (uint32_t)offset > UART_READ_SIZE) ? UART_READ_SIZE : (UINT)(size - (uint32_t)offset);
    ok = f_lseek(&s_file, (FSIZE_t)offset) == FR_OK && f_read(&s_file, data, want, &got) == FR_OK;
    if (f_close(&s_file) != FR_OK || !ok || got != want) {
        uart_send("ERR FILE_IO\r\n");
        return;
    }
    p = put_str(line, "DATA ");
    p = put_u32(p, (uint32_t)id, 0, ' '); *p++ = ' ';
    p = put_u32(p, (uint32_t)offset, 0, ' '); *p++ = ' ';
    p = put_u32(p, size, 0, ' '); *p++ = ' ';
    p = put_u32(p, got, 0, ' '); *p++ = ' ';
    p = put_u32(p, block_crc32(data, got), 0, ' ');
    p = put_str(p, "\r\n");
    if (BSP_UartWrite(line, (uint16_t)(p - line))) {
        (void)BSP_UartWrite(data, (uint16_t)got);
    }
}

static void cal_end(void)
{
    if (!s_cal_active) return;
    BSP_SetDacCode(cic_mid_code);
    s_cal_active = false;
    s_cal_dc = false;
    s_dc_ua = 0;
    s_page = PAGE_HOME;
    ui_home();
}

static void dc_reply(void)
{
    int32_t fields[6] = {s_dc_ua, cic_mid_code, s_params.gain_ppm, s_params.bias_na,
                         s_dc_verify, s_voltage_mid};
    uart_fields("FIT", fields, 6);
}

static void dc_sample(void)
{
    uint32_t start, i, sum = 0;
    uint16_t low = 4095, high = 0;
    int32_t fields[11] = {s_dc_ua, cic_mid_code, s_params.gain_ppm, s_params.bias_na,
                          s_dc_verify, s_voltage_mid, s_params.polarity, CIC_ADC_N};

    HAL_Delay(50);
    BSP_StartAdcDma(s_adc_buf, CIC_ADC_N);
    start = BSP_Millis();
    while (!BSP_AdcDone() && !BSP_AdcError() && BSP_Millis() - start < 50U) { }
    BSP_StopAdcDma();
    if (BSP_AdcError() || !BSP_AdcDone()) {
        cal_end();
        uart_send("ERR FIT_ADC\r\n");
        return;
    }
    for (i = 0; i < CIC_ADC_N; ++i) {
        uint16_t sample = s_adc_buf[i];
        sum += sample;
        if (sample < low) low = sample;
        if (sample > high) high = sample;
    }
    fields[8] = sum;
    fields[9] = low;
    fields[10] = high;
    uart_fields("FITADC", fields, 11);
}

static void dc_set(int16_t ua, bool verify, bool sample)
{
    char line[24];
    char *p = put_str(line, verify ? "CHECK " : "RAW ");
    p = put_i32(p, ua, 0, ' ');
    strcpy(p, " uA");
    s_dc_ua = ua;
    s_dc_verify = verify;
    s_cal_tick = BSP_Millis();
    BSP_SetDacCode((uint16_t)(verify ? cic_mid_code + fitted_offset(ua) : s_voltage_mid + current_offset(ua)));
    OLED_Clear();
    OLED_ShowString(0, 0, "DC CALIBRATION");
    OLED_ShowString(0, 24, line);
    OLED_Refresh();
    if (sample) dc_sample();
    else dc_reply();
}

static void dc_command(const char *args)
{
    int32_t value, bias;
    bool verify, sample;
    if (strncmp(args, "SAVE ", 5) == 0) {
        Params candidate = s_saved_params;
        args += 5;
        if (s_dc_ua || !s_dc_verify || !read_number(&args, &value, false) || !read_number(&args, &bias, false) ||
            *args || !fit_valid(value, bias)) {
            uart_send("ERR FIT_RANGE\r\n");
            return;
        }
        candidate.gain_ppm = value;
        candidate.bias_na = bias;
        if (!params_write(candidate)) {
            flash_error();
            return;
        }
        apply_fit(value, bias);
        dc_set(0, true, false);
        return;
    }
    sample = strncmp(args, "ADC ", 4) == 0;
    if (sample) args += 4;
    verify = strncmp(args, "CHECK ", 6) == 0;
    if (verify) args += 6;
    else if (strncmp(args, "RAW ", 4) == 0) args += 4;
    else { uart_send("ERR CMD\r\n"); return; }
    if (!read_number(&args, &value, false) || *args || value < -300 || value > 300 || value % 50) {
        uart_send("ERR FIT_RANGE\r\n");
        return;
    }
    dc_set((int16_t)value, verify, sample);
}

static void cal_reply(void)
{
    int32_t fields[4] = {s_cal_active, s_params.cal_dac, s_params.cal_ref, s_voltage_mid};
    uart_fields("CAL", fields, 4);
}

static void cal_save(const char *args)
{
    int32_t dac, ref;
    uint16_t mid;
    Params candidate = s_saved_params;
    if (!read_number(&args, &dac, false) || !read_number(&args, &ref, false) ||
        *args) {
        uart_send("ERR CAL_RANGE\r\n");
        return;
    }
    mid = cal_code(dac, ref);
    if (!mid) {
        uart_send("ERR CAL_RANGE\r\n");
        return;
    }
    /* Keep unsaved edits in RAM and previously saved test settings in Flash. */
    candidate.cal_dac = (uint16_t)dac;
    candidate.cal_ref = (uint16_t)ref;
    candidate.gain_ppm = 1000000;
    candidate.bias_na = 0;
    if (!params_write(candidate)) {
        flash_error();
        return;
    }
    s_params.cal_dac = (uint16_t)dac;
    s_params.cal_ref = (uint16_t)ref;
    s_voltage_mid = mid;
    apply_fit(1000000, 0);
    cal_end();
    cal_reply();
}

static void process_cmd(const char *cmd)
{
    char b[96];
    char *p;

    if (*cmd == '\0') return;
    if (strcmp(cmd, "STOP") == 0) {
        cal_end();
        s_stop_req = true;
        s_start_req = false;
        uart_send("OK STOP\r\n");
    } else if (strcmp(cmd, "HELLO") == 0) {
        cal_end();
        uart_send("HELLO CIC1 2\r\n");
    } else if (strcmp(cmd, "STATUS") == 0) {
        int32_t fields[2];
        fields[0] = s_running || s_start_req;
        fields[1] = s_sd_ok;
        uart_fields("STATUS", fields, 2);
    } else if (strcmp(cmd, "PARAMS") == 0) {
        uart_params("PARAMS");
    } else if (strcmp(cmd, "GET") == 0) {
        p = put_str(b, "I=");
        p = put_i32(p, s_result.i_safe_ua, 0, ' ');
        p = put_str(p, " EMC=");
        p = put_i32(p, s_result.emc_mv, 0, ' ');
        p = put_str(p, " EMA=");
        p = put_i32(p, s_result.ema_mv, 0, ' ');
        p = put_str(p, " Q=");
        p = put_i32(p, s_result.q_nc, 0, ' ');
        p = put_str(p, " CIC=");
        p = put_i32(p, (int32_t)(s_result.cic_uc_cm2 + 0.5f), 0, ' ');
        p = put_str(p, "\r\n");
        *p = '\0';
        uart_send(b);
    } else if (strcmp(cmd, "INFO") == 0) {
        char info[32];
        char *p = put_str(info, "CIC1 G474 1.0 ");
        p = put_i32(p, CIC_I_MAX_UA, 0, ' ');
        strcpy(p, "uA\r\n");
        uart_send(info);
    } else if (strcmp(cmd, "CAL?") == 0) {
        cal_reply();
    } else if (s_running || s_start_req) {
        uart_send("ERR BUSY\r\n");
    } else if (strcmp(cmd, "CAL END") == 0) {
        cal_end();
        cal_reply();
    } else if (s_cal_dc) {
        if (strncmp(cmd, "CAL FIT ", 8) == 0) dc_command(cmd + 8);
        else if (strcmp(cmd, "CAL DC PING") == 0) {
            s_cal_tick = BSP_Millis();
            dc_reply();
        } else uart_send("ERR CAL_ACTIVE\r\n");
    } else if (s_cal_active) {
        if (strcmp(cmd, "CAL PING") == 0) {
            s_cal_tick = BSP_Millis();
            cal_reply();
        } else if (strncmp(cmd, "CAL SAVE ", 9) == 0) {
            cal_save(cmd + 9);
        } else uart_send("ERR CAL_ACTIVE\r\n");
    } else if (strcmp(cmd, "LINE_ERROR") == 0) {
        uart_send("ERR LINE\r\n");
    } else if (strncmp(cmd, "READ ", 5) == 0) {
        uart_read_file(cmd + 5);
    } else if (s_page == PAGE_EDIT) {
        uart_send("ERR OLED_EDIT\r\n");
    } else if (strcmp(cmd, "CAL FIT BEGIN") == 0) {
        s_cal_active = true;
        s_cal_dc = true;
        dc_set(0, true, false);
    } else if (strcmp(cmd, "CAL BEGIN") == 0) {
        s_cal_active = true;
        s_cal_tick = BSP_Millis();
        BSP_SetDacCode(CIC_VREF_CODE); /* CH2 remains fixed at 2048. */
        OLED_Clear();
        OLED_ShowString(0, 0, "DAC CALIBRATION");
        OLED_ShowString(0, 24, "CH1/CH2 = 2048");
        OLED_Refresh();
        cal_reply();
    } else if (strncmp(cmd, "CAL ", 4) == 0) {
        uart_send("ERR CAL_OFF\r\n");
    } else if (strcmp(cmd, "START") == 0 || strncmp(cmd, "START ", 6) == 0) {
        if (cmd[5] == ' ' && !apply_config(cmd + 6)) {
            uart_send("ERR PARAM\r\n");
        } else {
            s_start_req = true;
        }
    } else if (strncmp(cmd, "APPLY ", 6) == 0) {
        if (!apply_config(cmd + 6)) {
            uart_send("ERR PARAM\r\n");
        } else {
            uart_params("PARAMS");
        }
    } else if (strcmp(cmd, "SAVE") == 0) {
        if (params_save()) uart_send("OK\r\n");
        else flash_error();
    } else if (strncmp(cmd, "SET ", 4) == 0) {
        const char *kv = cmd + 4;
        uint8_t i;
        for (i = 0; i < WIRE_PARAM_COUNT; i++) {
            const char *name = (i == 13U && strncmp(kv, "SAVE=", 5) == 0) ? "SAVE" : s_limits[i].name;
            size_t n = strlen(name);
            if (strncmp(kv, name, n) == 0 && kv[n] == '=') {
                int32_t value;
                const char *arg = kv + n + 1;
                if (read_number(&arg, &value, i == 0U) && *arg == '\0' &&
                    value >= s_limits[i].min && value <= s_limits[i].max) {
                    param_assign(i, value);
                    uart_send("OK\r\n");
                    return;
                }
                break;
            }
        }
        uart_send("ERR PARAM\r\n");
    } else {
        uart_send("ERR CMD\r\n");
    }
}

void App_UartRxByte(uint8_t c)
{
    if (c == '\r') {
        /* ignore */
    } else if (c == '\n') {
        s_rx_line[s_rx_len] = '\0';
        if (!s_cmd_ready) {
            if (s_rx_invalid) {
                memcpy(s_pending_cmd, "LINE_ERROR", sizeof("LINE_ERROR"));
            } else {
                memcpy(s_pending_cmd, s_rx_line, s_rx_len + 1U);
            }
            s_cmd_ready = true;
        }
        s_rx_len = 0;
        s_rx_invalid = false;
    } else if (c >= 32U && c <= 126U && s_rx_len < sizeof(s_rx_line) - 1U) {
        s_rx_line[s_rx_len++] = (char)c;
    } else {
        s_rx_invalid = true;
    }
}

void App_UartRxError(void)
{
    s_rx_invalid = true;
}

static void service_uart(void)
{
    if (s_cmd_ready) {
        char cmd[UART_LINE_SIZE];
        strcpy(cmd, s_pending_cmd);
        s_cmd_ready = false;
        process_cmd(cmd);
    }
}

void App_Init(void)
{
    BSP_Init();
    OLED_Init();
    (void)storage_init();

    s_last_ui = BSP_Millis();
    s_page = PAGE_HOME;
    s_btn3_prev = false;
    s_btn3_long_sent = false;
    s_menu_idx = 0;
    s_param_idx = 0;
    s_start_req = false;
    s_stop_req = false;
    s_result_shown = false;

    BSP_UartStartRx();
    ui_home();
    BSP_Led(1, true);
    BSP_Led(3, s_sd_ok);
    BSP_Led(4, false);
}

void App_Loop(void)
{
    uint32_t now = BSP_Millis();
    bool b3 = BSP_Button(2);

    if (s_cal_active && now - s_cal_tick >= 10000U) cal_end();
    service_uart();
    if (s_cal_active) {
        s_btn3_prev = b3;
        s_btn3_long_sent = true;
        return;
    }

    if (!s_running) {
        if (b3 && !s_btn3_prev) {
            s_btn3_t = now;
            s_btn3_long_sent = false;
        }
        if (b3 && s_btn3_prev && !s_btn3_long_sent &&
            (now - s_btn3_t) > 1000U) {
            s_btn3_long_sent = true;
            if (s_page == PAGE_HOME) {
                s_page = PAGE_MENU;
                s_menu_idx = 0;
                ui_menu();
            } else if (s_page == PAGE_MENU) {
                s_page = PAGE_HOME;
                s_result_shown = false;
                ui_home();
            } else if (s_page == PAGE_PARAM) {
                s_page = PAGE_MENU;
                ui_menu();
            } else if (s_page == PAGE_EDIT) {
                s_params = s_edit_backup;
                s_page = PAGE_PARAM;
                ui_param_list();
            } else {
                s_page = PAGE_HOME;
                s_result_shown = false;
                BSP_Led(4, false);
                ui_home();
            }
        }
        if (!b3 && s_btn3_prev) {
            if (!s_btn3_long_sent) {
                if (s_page == PAGE_HOME) {
                    s_start_req = true;
                } else if (s_page == PAGE_MENU) {
                    if (s_menu_idx == 0U) {
                        s_page = PAGE_HOME;
                        s_start_req = true;
                    } else if (s_menu_idx == 1U) {
                        s_page = PAGE_PARAM;
                        s_param_idx = 0;
                        ui_param_list();
                    } else if (s_menu_idx == 2U) {
                        params_save();
                        s_page = PAGE_HOME;
                        s_result_shown = false;
                        ui_home();
                    } else {
                        s_page = PAGE_HOME;
                        s_result_shown = false;
                        ui_home();
                    }
                } else if (s_page == PAGE_PARAM) {
                    s_edit_backup = s_params;
                    s_page = PAGE_EDIT;
                    ui_param_edit();
                } else if (s_page == PAGE_EDIT) {
                    params_save();
                    s_page = PAGE_PARAM;
                    ui_param_list();
                } else if (s_page == PAGE_RESULT) {
                    s_page = PAGE_PLOT;
                    ui_plot();
                } else if (s_page == PAGE_PLOT) {
                    s_page = PAGE_HOME;
                    s_result_shown = false;
                    BSP_Led(4, false);
                    ui_home();
                } else {
                    s_page = PAGE_HOME;
                    s_result_shown = false;
                    BSP_Led(4, false);
                    ui_home();
                }
            }
            s_btn3_long_sent = false;
        }
        s_btn3_prev = b3;

        if (BSP_Button(0) && (now - s_last_btn) > 200U) {
            s_last_btn = now;
            if (s_page == PAGE_HOME) {
                if (s_params.mode != 0U) {
                    s_params.i_manual_ua = (int16_t)(s_params.i_manual_ua - 5);
                    if (s_params.i_manual_ua < 1) s_params.i_manual_ua = 1;
                } else {
                    s_params.i_max_ua = (int16_t)(s_params.i_max_ua - 5);
                    if (s_params.i_max_ua < 10) s_params.i_max_ua = 10;
                }
                ui_home();
            } else if (s_page == PAGE_MENU) {
                s_menu_idx = (uint8_t)((s_menu_idx + 3U) % 4U);
                ui_menu();
            } else if (s_page == PAGE_PARAM) {
                s_param_idx = (uint8_t)((s_param_idx + PARAM_COUNT - 1U) % PARAM_COUNT);
                ui_param_list();
            } else if (s_page == PAGE_EDIT) {
                param_set(s_param_idx, -param_step(s_param_idx));
                ui_param_edit();
            }
        }
        if (BSP_Button(1) && (now - s_last_btn) > 200U) {
            s_last_btn = now;
            if (s_page == PAGE_HOME) {
                if (s_params.mode != 0U) {
                    s_params.i_manual_ua = (int16_t)(s_params.i_manual_ua + 5);
                    if (s_params.i_manual_ua > CIC_I_MAX_UA) s_params.i_manual_ua = CIC_I_MAX_UA;
                } else {
                    s_params.i_max_ua = (int16_t)(s_params.i_max_ua + 5);
                    if (s_params.i_max_ua > CIC_I_MAX_UA) s_params.i_max_ua = CIC_I_MAX_UA;
                }
                ui_home();
            } else if (s_page == PAGE_MENU) {
                s_menu_idx = (uint8_t)((s_menu_idx + 1U) % 4U);
                ui_menu();
            } else if (s_page == PAGE_PARAM) {
                s_param_idx = (uint8_t)((s_param_idx + 1U) % PARAM_COUNT);
                ui_param_list();
            } else if (s_page == PAGE_EDIT) {
                param_set(s_param_idx, param_step(s_param_idx));
                ui_param_edit();
            }
        }
    }

    if (s_start_req && !s_running) {
        int32_t fields[7];
        s_start_req = false;
        s_stop_req = false;
        s_trial_no = 0;
        s_error = 0;
        memset(&s_result, 0, sizeof(s_result));
        s_result_shown = false;
        s_running = true;
        if (!s_sd_ok) {
            (void)storage_init();
            BSP_Led(3, s_sd_ok);
        }
        uart_params("RUN");
        BSP_Led(2, true);
        BSP_Led(4, false);
        if (s_params.mode != 0U) {
            run_manual();
        } else {
            run_search();
        }
        service_uart();
        fields[0] = s_error ? 2 : (s_stop_req ? 1 : 0);
        fields[1] = s_error;
        fields[2] = s_result.i_safe_ua;
        fields[3] = s_result.emc_mv;
        fields[4] = s_result.ema_mv;
        fields[5] = s_result.q_nc;
        fields[6] = (int32_t)(s_result.cic_uc_cm2 * 1000.0f + 0.5f);
        uart_fields("DONE", fields, 7);
        s_running = false;
        BSP_Led(2, false);
        if (s_error != 0U) {
            BSP_Led(4, true);
            s_page = PAGE_ERROR;
            ui_error(s_error);
        } else if (!s_stop_req) {
            s_page = PAGE_RESULT;
            ui_result();
        } else {
            s_page = PAGE_HOME;
            s_btn3_long_sent = true;
            s_btn3_prev = BSP_Button(2);
            ui_home();
        }
        s_result_shown = true;
        s_last_ui = now;
    }

    if (!s_running && s_page == PAGE_HOME && !s_result_shown &&
        (now - s_last_ui) > 1000U) {
        s_last_ui = now;
        ui_home();
    }
}
