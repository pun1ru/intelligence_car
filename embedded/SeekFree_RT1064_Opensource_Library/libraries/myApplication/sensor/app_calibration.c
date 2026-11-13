#include "app_calibration.h"

#include "drv_nvm.h"
#include "general_define.h"
#include "running_stats.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define APP_GYRO_STORE_MAGIC   0x47594231UL
#define APP_GYRO_STORE_VERSION 1U
/* 外部 Flash 最后一页留给校准记录，链接脚本同步截到该页之前。 */
#define APP_GYRO_STORE_PAGE_INDEX (DRV_NVM_PAGE_COUNT - 1U)

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t sample_count;
    float bias_dps[3];
    uint32_t crc32;
} app_gyro_store_record_t;

#define APP_GYRO_STORE_WORD_COUNT \
    ((sizeof(app_gyro_store_record_t) + 3U) / 4U)
typedef char app_gyro_store_record_word_alignment_check[
    ((sizeof(app_gyro_store_record_t) % 4U) == 0U) ? 1 : -1];

typedef struct
{
    running_stats3_t stats;
    app_accel_calibration_result_t result;
} app_accel_calibration_t;

typedef struct
{
    running_stats3_t bias_stats;
    running_stats3_t noise_stats;
    app_gyro_calibration_result_t result;
} app_gyro_calibration_t;

static app_accel_calibration_t accel_calibration;
static app_gyro_calibration_t gyro_calibration;

static uint32_t app_gyro_store_crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t index;
    uint8_t bit;

    for (index = 0U; index < length; index++)
    {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^
                  (0xEDB88320UL & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

static uint8_t app_gyro_store_record_valid(
    const app_gyro_store_record_t *record)
{
    uint8_t axis;
    uint32_t crc;

    if ((record->magic != APP_GYRO_STORE_MAGIC) ||
        (record->version != APP_GYRO_STORE_VERSION) ||
        (record->size != (uint16_t)sizeof(*record)) ||
        (record->sample_count < IMU_CALIBRATION_MIN_SAMPLES))
    {
        return 0U;
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        if (!isfinite(record->bias_dps[axis]) ||
            (fabsf(record->bias_dps[axis]) > IMU_CALIBRATION_GYRO_MAX_DPS))
        {
            return 0U;
        }
    }
    crc = app_gyro_store_crc32((const uint8_t *)record,
                               (uint32_t)offsetof(app_gyro_store_record_t,
                                                   crc32));
    return (crc == record->crc32) ? 1U : 0U;
}

uint8_t app_calibration_gyro_bias_load(app_gyro_calibration_result_t *result)
{
    app_gyro_store_record_t record;
    uint32_t words[APP_GYRO_STORE_WORD_COUNT];
    uint8_t axis;

    if (result == NULL)
    {
        return 0U;
    }
    memset(words, 0, sizeof(words));
    if (drv_nvm_read_words(APP_GYRO_STORE_PAGE_INDEX, words,
                           (uint16_t)APP_GYRO_STORE_WORD_COUNT) == 0U)
    {
        return 0U;
    }
    memcpy(&record, words, sizeof(record));
    if (app_gyro_store_record_valid(&record) == 0U)
    {
        return 0U;
    }

    memset(result, 0, sizeof(*result));
    result->complete = 1U;
    result->bias_sample_count = record.sample_count;
    for (axis = 0U; axis < 3U; axis++)
    {
        result->gyro_bias_dps[axis] = record.bias_dps[axis];
    }
    /* 让 0x81 校准遥测和 TFT 在校准模式启动时就能看到当前生效的持久零偏。 */
    gyro_calibration.result = *result;
    return 1U;
}

uint8_t app_calibration_gyro_bias_save(
    const app_gyro_calibration_result_t *result)
{
    app_gyro_store_record_t record;
    app_gyro_store_record_t verify;
    uint32_t words[APP_GYRO_STORE_WORD_COUNT];
    uint8_t axis;

    if ((result == NULL) || (result->complete == 0U) ||
        (result->bias_sample_count < IMU_CALIBRATION_MIN_SAMPLES))
    {
        return 0U;
    }
    for (axis = 0U; axis < 3U; axis++)
    {
        if (!isfinite(result->gyro_bias_dps[axis]) ||
            (fabsf(result->gyro_bias_dps[axis]) > IMU_CALIBRATION_GYRO_MAX_DPS))
        {
            return 0U;
        }
    }

    memset(&record, 0, sizeof(record));
    record.magic = APP_GYRO_STORE_MAGIC;
    record.version = APP_GYRO_STORE_VERSION;
    record.size = (uint16_t)sizeof(record);
    record.sample_count = result->bias_sample_count;
    memcpy(record.bias_dps, result->gyro_bias_dps, sizeof(record.bias_dps));
    record.crc32 = app_gyro_store_crc32((const uint8_t *)&record,
                                        (uint32_t)offsetof(
                                            app_gyro_store_record_t, crc32));

    memset(words, 0, sizeof(words));
    memcpy(words, &record, sizeof(record));
    if (drv_nvm_write_words(APP_GYRO_STORE_PAGE_INDEX, words,
                            (uint16_t)APP_GYRO_STORE_WORD_COUNT) == 0U)
    {
        return 0U;
    }
    memset(words, 0, sizeof(words));
    if (drv_nvm_read_words(APP_GYRO_STORE_PAGE_INDEX, words,
                           (uint16_t)APP_GYRO_STORE_WORD_COUNT) == 0U)
    {
        return 0U;
    }
    memcpy(&verify, words, sizeof(verify));
    return ((app_gyro_store_record_valid(&verify) != 0U) &&
            (memcmp(&record, &verify, sizeof(record)) == 0)) ? 1U : 0U;
}

static void app_accel_calibration_begin(app_accel_calibration_t *calibration)
{
    if (calibration != NULL)
    {
        memset(calibration, 0, sizeof(*calibration));
        calibration->result.active = 1U;
    }
}

static void app_accel_calibration_add(app_accel_calibration_t *calibration,
                               const app_imu_sample_t *sample)
{
    float norm;
    float normalized[3];

    if ((calibration == NULL) || (sample == NULL))
    {
        return;
    }
    norm = sqrtf(sample->acc_x_g * sample->acc_x_g +
                 sample->acc_y_g * sample->acc_y_g +
                 sample->acc_z_g * sample->acc_z_g);
    if (norm <= 1.0e-6f)
    {
        return;
    }
    normalized[0] = sample->acc_x_g / norm;
    normalized[1] = sample->acc_y_g / norm;
    normalized[2] = sample->acc_z_g / norm;
    running_stats3_add(&calibration->stats, normalized);
}

static void app_accel_calibration_finish(app_accel_calibration_t *calibration)
{
    uint8_t axis;

    if (calibration == NULL)
    {
        return;
    }
    calibration->result.sample_count = calibration->stats.count;
    running_stats3_variance(&calibration->stats,
                            calibration->result.noise_variance_norm2);
    for (axis = 0U; axis < 3U; axis++)
    {
        calibration->result.mean_norm[axis] = calibration->stats.mean[axis];
        calibration->result.noise_stddev_norm[axis] =
            sqrtf(calibration->result.noise_variance_norm2[axis]);
    }
    calibration->result.active = 0U;
    calibration->result.complete = (calibration->stats.count > 1U) ? 1U : 0U;
}

static void app_gyro_calibration_begin(app_gyro_calibration_t *calibration)
{
    if (calibration != NULL)
    {
        memset(calibration, 0, sizeof(*calibration));
        calibration->result.active = 1U;
    }
}

static void app_gyro_calibration_add_bias(app_gyro_calibration_t *calibration,
                                   const app_imu_sample_t *sample)
{
    float gyro[3];

    if ((calibration == NULL) || (sample == NULL))
    {
        return;
    }
    gyro[0] = sample->gyro_x_dps;
    gyro[1] = sample->gyro_y_dps;
    gyro[2] = sample->gyro_z_dps;
    running_stats3_add(&calibration->bias_stats, gyro);
}

static void app_gyro_calibration_add_noise(app_gyro_calibration_t *calibration,
                                    const app_imu_sample_t *sample)
{
    float corrected[3];

    if ((calibration == NULL) || (sample == NULL))
    {
        return;
    }
    corrected[0] = sample->gyro_x_dps - calibration->bias_stats.mean[0];
    corrected[1] = sample->gyro_y_dps - calibration->bias_stats.mean[1];
    corrected[2] = sample->gyro_z_dps - calibration->bias_stats.mean[2];
    running_stats3_add(&calibration->noise_stats, corrected);
}

static void app_gyro_calibration_finish(app_gyro_calibration_t *calibration)
{
    uint8_t axis;

    if (calibration == NULL)
    {
        return;
    }
    calibration->result.bias_sample_count = calibration->bias_stats.count;
    calibration->result.noise_sample_count = calibration->noise_stats.count;
    running_stats3_variance(&calibration->noise_stats,
                            calibration->result.gyro_noise_variance_dps2);
    for (axis = 0U; axis < 3U; axis++)
    {
        calibration->result.gyro_bias_dps[axis] = calibration->bias_stats.mean[axis];
        calibration->result.gyro_noise_stddev_dps[axis] =
            sqrtf(calibration->result.gyro_noise_variance_dps2[axis]);
    }
    calibration->result.active = 0U;
    calibration->result.complete =
        (calibration->bias_stats.count > 1U &&
         calibration->noise_stats.count > 1U) ? 1U : 0U;
}

void app_calibration_accel_start(void)
{
    app_accel_calibration_begin(&accel_calibration);
}

void app_calibration_accel_sample(const app_imu_sample_t *sample)
{
    app_accel_calibration_add(&accel_calibration, sample);
}

void app_calibration_accel_complete(void)
{
    app_accel_calibration_finish(&accel_calibration);
}

void app_calibration_accel_result(app_accel_calibration_result_t *result)
{
    if (result != NULL)
    {
        *result = accel_calibration.result;
    }
}

void app_calibration_gyro_start(void)
{
    app_gyro_calibration_begin(&gyro_calibration);
}

void app_calibration_gyro_bias_sample(const app_imu_sample_t *sample)
{
    app_gyro_calibration_add_bias(&gyro_calibration, sample);
}

void app_calibration_gyro_noise_sample(const app_imu_sample_t *sample)
{
    app_gyro_calibration_add_noise(&gyro_calibration, sample);
}

void app_calibration_gyro_complete(void)
{
    app_gyro_calibration_finish(&gyro_calibration);
}

void app_calibration_gyro_bias_complete(void)
{
    uint8_t axis;

    gyro_calibration.result.bias_sample_count =
        gyro_calibration.bias_stats.count;
    for (axis = 0U; axis < 3U; axis++)
    {
        gyro_calibration.result.gyro_bias_dps[axis] =
            gyro_calibration.bias_stats.mean[axis];
        gyro_calibration.result.gyro_noise_variance_dps2[axis] = 0.0f;
        gyro_calibration.result.gyro_noise_stddev_dps[axis] = 0.0f;
    }
    gyro_calibration.result.noise_sample_count = 0U;
    gyro_calibration.result.active = 0U;
    gyro_calibration.result.complete =
        (gyro_calibration.bias_stats.count > 1U) ? 1U : 0U;
}

void app_calibration_gyro_result(app_gyro_calibration_result_t *result)
{
    if (result != NULL)
    {
        *result = gyro_calibration.result;
    }
}
