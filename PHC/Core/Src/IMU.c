#include "IMU.h"
#include "I2C.h"

#define MAG_ADDR         0x0CU
#define MPU_WHO_AM_I     0x75U
#define MPU_PWR_MGMT_1   0x6BU
#define MPU_CONFIG       0x1AU
#define MPU_GYRO_CONFIG  0x1BU
#define MPU_ACCEL_CONFIG 0x1CU
#define MPU_INT_PIN_CFG  0x37U
#define MPU_DATA_START   0x3BU
#define MAG_WHO_AM_I     0x00U
#define MAG_ST1          0x02U
#define MAG_CNTL1        0x0AU
#define IMU_SAMPLE_PERIOD_MS 100U
#define IMU_RETRY_PERIOD_MS 1000U

uint8_t IMU_mpu_id;
uint8_t IMU_mag_id;
uint8_t IMU_mpu_addr;
uint8_t IMU_id68, IMU_id69;
uint8_t IMU_fail_step;
uint32_t IMU_i2c_error;
HAL_StatusTypeDef IMU_i2c_status;
IMU_Data_t IMU_data;
uint8_t IMU_ready;
uint32_t IMU_sample_count;
uint8_t IMU_bus_before_scl, IMU_bus_before_sda, IMU_bus_recovered;
static uint32_t imu_sample_ms;
static uint32_t imu_retry_ms;

static HAL_StatusTypeDef IMU_WriteConfig(uint8_t reg, uint8_t value, uint8_t step)
{
  HAL_StatusTypeDef status = I2C_WriteByte(IMU_mpu_addr, reg, value);
  if (status != HAL_OK)
  {
    IMU_fail_step = step;
    IMU_i2c_status = status;
    IMU_i2c_error = HAL_I2C_GetError(&hi2c2);
  }
  return status;
}

static int16_t IMU_BigEndian(const uint8_t *bytes)
{
  return (int16_t)((uint16_t)((uint16_t)bytes[0] << 8) | bytes[1]);
}

HAL_StatusTypeDef IMU_Init(void)
{
  uint8_t address;
  uint8_t id;
  HAL_StatusTypeDef status;
  IMU_ready = 0U;
  IMU_mpu_id = 0U;
  IMU_mag_id = 0U;
  IMU_mpu_addr = 0U;
  IMU_id68 = 0U;
  IMU_id69 = 0U;
  IMU_fail_step = 1U;
  IMU_i2c_error = HAL_I2C_ERROR_NONE;
  IMU_i2c_status = HAL_OK;
  /* AD0 接地为 0x68，接高电平为 0x69；两种接法都试。 */
  for (address = 0x68U; address <= 0x69U; address++)
  {
    id = 0U;
    status = I2C_Read(address, MPU_WHO_AM_I, &id, 1U);
    if (status != HAL_OK)
    {
      if (address == 0x68U)
      {
        IMU_i2c_status = status;
        IMU_i2c_error = HAL_I2C_GetError(&hi2c2);
      }
      continue;
    }
    if (address == 0x68U) IMU_id68 = id;
    else IMU_id69 = id;
    /* 0x71=MPU9250，0x73=MPU9255，0x70=MPU6500/兼容六轴芯片。 */
    if ((id == 0x70U) || (id == 0x71U) || (id == 0x73U))
    {
      IMU_mpu_addr = address;
      IMU_mpu_id = id;
      break;
    }
  }
  /* 接受 MPU9250/9255 以及寄存器兼容的 MPU6500（0x70）。 */
  if (IMU_mpu_addr == 0U) return HAL_ERROR;

  /* 退出睡眠，使用 X 轴陀螺仪 PLL；设置低通、±250°/s、±2g。 */
  if (IMU_WriteConfig(MPU_PWR_MGMT_1, 0x01U, 2U) != HAL_OK) return HAL_ERROR;
  HAL_Delay(10U);
  if (IMU_WriteConfig(MPU_CONFIG, 0x03U, 3U) != HAL_OK) return HAL_ERROR;
  if (IMU_WriteConfig(MPU_GYRO_CONFIG, 0x00U, 4U) != HAL_OK) return HAL_ERROR;
  if (IMU_WriteConfig(MPU_ACCEL_CONFIG, 0x00U, 5U) != HAL_OK) return HAL_ERROR;

  /* 旁路 AUX I2C，让主控直接访问 AK8963 磁力计。 */
  if (IMU_WriteConfig(MPU_INT_PIN_CFG, 0x02U, 6U) != HAL_OK) return HAL_ERROR;
  HAL_Delay(10U);
  if ((I2C_Read(MAG_ADDR, MAG_WHO_AM_I, &IMU_mag_id, 1U) == HAL_OK) &&
      (IMU_mag_id == 0x48U))
  {
    /* 先停再进入连续测量模式 2，16 位，100 Hz。 */
    status = I2C_WriteByte(MAG_ADDR, MAG_CNTL1, 0x00U);
    if (status != HAL_OK)
    {
      IMU_fail_step = 7U;
      IMU_i2c_status = status;
      IMU_i2c_error = HAL_I2C_GetError(&hi2c2);
      return HAL_ERROR;
    }
    HAL_Delay(1U);
    status = I2C_WriteByte(MAG_ADDR, MAG_CNTL1, 0x16U);
    if (status != HAL_OK)
    {
      IMU_fail_step = 7U;
      IMU_i2c_status = status;
      IMU_i2c_error = HAL_I2C_GetError(&hi2c2);
      return HAL_ERROR;
    }
    HAL_Delay(10U);
  }
  IMU_fail_step = 0U;
  IMU_ready = 1U;
  imu_sample_ms = HAL_GetTick();
  imu_retry_ms = HAL_GetTick() - IMU_RETRY_PERIOD_MS;
  return HAL_OK;
}

HAL_StatusTypeDef IMU_Read(IMU_Data_t *data)
{
  uint8_t raw[14];
  uint8_t mag[8];
  if ((data == 0) || (IMU_mpu_addr == 0U)) return HAL_ERROR;

  /* 一次连续读取 14 字节，使加速度和角速度属于同一批寄存器数据。
   * control.c 的 10 ms 循环接收这些原始量，再计算倾角和角速度。
   */
  if (I2C_Read(IMU_mpu_addr, MPU_DATA_START, raw, sizeof(raw)) != HAL_OK)
    return HAL_ERROR;
  data->ax = IMU_BigEndian(&raw[0]);
  data->ay = IMU_BigEndian(&raw[2]);
  data->az = IMU_BigEndian(&raw[4]);
  data->temperature = IMU_BigEndian(&raw[6]);
  data->gx = IMU_BigEndian(&raw[8]);
  data->gy = IMU_BigEndian(&raw[10]);
  data->gz = IMU_BigEndian(&raw[12]);
  data->mag_valid = 0U;

  if (IMU_mag_id == 0x48U)
  {
    /* ST1 表示有新数据；读到 ST2 才会释放 AK8963 的数据寄存器。 */
    if ((I2C_Read(MAG_ADDR, MAG_ST1, mag, sizeof(mag)) == HAL_OK) &&
        ((mag[0] & 0x01U) != 0U) && ((mag[7] & 0x08U) == 0U))
    {
      data->mx = (int16_t)((uint16_t)mag[1] | ((uint16_t)mag[2] << 8));
      data->my = (int16_t)((uint16_t)mag[3] | ((uint16_t)mag[4] << 8));
      data->mz = (int16_t)((uint16_t)mag[5] | ((uint16_t)mag[6] << 8));
      data->mag_valid = 1U;
    }
  }
  return HAL_OK;
}

void IMU_Process(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - imu_sample_ms) < IMU_SAMPLE_PERIOD_MS) return;
  imu_sample_ms = now;

  if (IMU_ready && (IMU_Read(&IMU_data) == HAL_OK))
  {
    IMU_sample_count++;
    return;
  }

  IMU_ready = 0U;
  if ((uint32_t)(now - imu_retry_ms) < IMU_RETRY_PERIOD_MS) return;
  imu_retry_ms = now;
  /* I2C 故障恢复属于传感器运行逻辑，不依赖打印模块。 */
  IMU_bus_before_scl = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET);
  IMU_bus_before_sda = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET);
  IMU_bus_recovered = 0U;
  if ((!IMU_bus_before_scl) || (!IMU_bus_before_sda))
    IMU_bus_recovered = (I2C_Recover() == HAL_OK);
  (void)IMU_Init();
}
