/* BME280 surucusu. Register adresleri ve hesaplar Bosch BME280 datasheet'inden. */
#include "bme280.h"

/* Register adresleri */
#define REG_CALIB_TP     0x88U   /* sicaklik ve basinc duzeltmeleri, 24 byte */
#define REG_CALIB_H1     0xA1U
#define REG_CHIP_ID      0xD0U
#define REG_RESET        0xE0U
#define REG_CALIB_H2     0xE1U   /* kalan nem duzeltmeleri, 7 byte */
#define REG_CTRL_HUM     0xF2U
#define REG_STATUS       0xF3U
#define REG_CTRL_MEAS    0xF4U
#define REG_CONFIG       0xF5U
#define REG_DATA         0xF7U   /* basinc 3, sicaklik 3, nem 2 byte */

#define CHIP_ID_BME280   0x60U
#define RESET_COMMAND    0xB6U
#define STATUS_IM_UPDATE 0x01U   /* 1 iken sensor duzeltme sayilarini hazirliyor */

/* Ayarlar */
#define HUM_X1           0x01U                               /* nemi 1 kez olc */
#define TEMP_X1_PRESS_X1 ((1U << 5) | (1U << 2))             /* sicaklik ve basinci 1 kez olc */
#define MODE_NORMAL      0x03U                               /* surekli kendi kendine olc */
#define STANDBY_500MS    (4U << 5)                           /* iki olcum arasi 500 ms */

#define TIMEOUT_MS       100U
#define RESET_TRIES      10U

/* HAL, 7 bitlik adresi 1 bit sola kaydirilmis ister */
static BME280_Status read_regs(BME280_t *dev, uint8_t reg, uint8_t *data, uint16_t len)
{
  if (HAL_I2C_Mem_Read(dev->i2c, (uint16_t)(dev->address << 1), reg,
                       I2C_MEMADD_SIZE_8BIT, data, len, TIMEOUT_MS) != HAL_OK)
  {
    return BME280_I2C_ERROR;
  }
  return BME280_OK;
}

static BME280_Status write_reg(BME280_t *dev, uint8_t reg, uint8_t value)
{
  if (HAL_I2C_Mem_Write(dev->i2c, (uint16_t)(dev->address << 1), reg,
                        I2C_MEMADD_SIZE_8BIT, &value, 1, TIMEOUT_MS) != HAL_OK)
  {
    return BME280_I2C_ERROR;
  }
  return BME280_OK;
}

/* Iki byte'i tek sayi yapar. Sensor once kucuk byte'i gonderir. */
static uint16_t join_u16(const uint8_t *b)
{
  return (uint16_t)((b[1] << 8) | b[0]);
}

static BME280_Status read_calibration(BME280_t *dev)
{
  uint8_t tp[24];
  uint8_t h[7];
  BME280_Calib *c = &dev->calib;

  if (read_regs(dev, REG_CALIB_TP, tp, sizeof(tp)) != BME280_OK) { return BME280_I2C_ERROR; }
  if (read_regs(dev, REG_CALIB_H1, &c->H1, 1) != BME280_OK)      { return BME280_I2C_ERROR; }
  if (read_regs(dev, REG_CALIB_H2, h, sizeof(h)) != BME280_OK)   { return BME280_I2C_ERROR; }

  c->T1 = join_u16(&tp[0]);
  c->T2 = (int16_t)join_u16(&tp[2]);
  c->T3 = (int16_t)join_u16(&tp[4]);

  c->P1 = join_u16(&tp[6]);
  c->P2 = (int16_t)join_u16(&tp[8]);
  c->P3 = (int16_t)join_u16(&tp[10]);
  c->P4 = (int16_t)join_u16(&tp[12]);
  c->P5 = (int16_t)join_u16(&tp[14]);
  c->P6 = (int16_t)join_u16(&tp[16]);
  c->P7 = (int16_t)join_u16(&tp[18]);
  c->P8 = (int16_t)join_u16(&tp[20]);
  c->P9 = (int16_t)join_u16(&tp[22]);

  c->H2 = (int16_t)join_u16(&h[0]);
  c->H3 = h[2];
  /* H4 ve H5 12 bitliktir, h[4] byte'ini yari yariya paylasirlar */
  c->H4 = (int16_t)((int8_t)h[3] * 16 + (h[4] & 0x0F));
  c->H5 = (int16_t)((int8_t)h[5] * 16 + (h[4] >> 4));
  c->H6 = (int8_t)h[6];

  return BME280_OK;
}

/* Ham sicakligi 0.01 derece cinsinden verir (2508 = 25.08 C).
   t_fine, basinc ve nem hesabinda da kullanilir. */
static int32_t compensate_temperature(const BME280_Calib *c, int32_t raw, int32_t *t_fine)
{
  int32_t a = (((raw >> 3) - ((int32_t)c->T1 * 2)) * c->T2) >> 11;
  int32_t d = (raw >> 4) - (int32_t)c->T1;
  int32_t b = (((d * d) >> 12) * c->T3) >> 14;

  *t_fine = a + b;
  return (*t_fine * 5 + 128) >> 8;
}

/* Sonuc Pa * 256 cinsindendir */
static uint32_t compensate_pressure(const BME280_Calib *c, int32_t raw, int32_t t_fine)
{
  int64_t v1 = (int64_t)t_fine - 128000;
  int64_t v2 = v1 * v1 * c->P6;
  int64_t p;

  v2 += v1 * c->P5 * (1LL << 17);
  v2 += c->P4 * (1LL << 35);
  v1 = ((v1 * v1 * c->P3) >> 8) + v1 * c->P2 * (1LL << 12);
  v1 = (((1LL << 47) + v1) * c->P1) >> 33;
  if (v1 == 0)
  {
    return 0;   /* sifira bolmeyi onler */
  }

  p = 1048576 - raw;
  p = ((p * (1LL << 31) - v2) * 3125) / v1;
  v1 = (c->P9 * (p >> 13) * (p >> 13)) >> 25;
  v2 = (c->P8 * p) >> 19;
  return (uint32_t)(((p + v1 + v2) >> 8) + c->P7 * 16);
}

/* Sonuc yuzde * 1024 cinsindendir */
static uint32_t compensate_humidity(const BME280_Calib *c, int32_t raw, int32_t t_fine)
{
  int32_t t = t_fine - 76800;
  int32_t x = (raw * 16384 - c->H4 * 1048576 - c->H5 * t + 16384) >> 15;
  int32_t y = (((t * c->H6) >> 10) * (((t * c->H3) >> 11) + 32768)) >> 10;
  int32_t v;

  y = ((y + 2097152) * c->H2 + 8192) >> 14;
  v = x * y;
  v -= ((((v >> 15) * (v >> 15)) >> 7) * c->H1) >> 4;

  if (v < 0)         { v = 0; }           /* %0'in altina inmesin */
  if (v > 419430400) { v = 419430400; }   /* %100'un ustune cikmasin */
  return (uint32_t)(v >> 12);
}

BME280_Status BME280_Init(BME280_t *dev, I2C_HandleTypeDef *i2c)
{
  uint8_t status = STATUS_IM_UPDATE;

  dev->i2c = i2c;
  dev->chip_id = 0;

  /* 1. Sensoru bul: modulune gore adres 0x76 veya 0x77 olur */
  dev->address = 0x76;
  if (HAL_I2C_IsDeviceReady(i2c, (uint16_t)(dev->address << 1), 3, TIMEOUT_MS) != HAL_OK)
  {
    dev->address = 0x77;
    if (HAL_I2C_IsDeviceReady(i2c, (uint16_t)(dev->address << 1), 3, TIMEOUT_MS) != HAL_OK)
    {
      dev->address = 0;
      return BME280_NOT_FOUND;
    }
  }

  /* 2. Gercekten BME280 mi? */
  if (read_regs(dev, REG_CHIP_ID, &dev->chip_id, 1) != BME280_OK) { return BME280_I2C_ERROR; }
  if (dev->chip_id != CHIP_ID_BME280)                             { return BME280_WRONG_CHIP; }

  /* 3. Sifirla ve hazir olmasini bekle */
  if (write_reg(dev, REG_RESET, RESET_COMMAND) != BME280_OK) { return BME280_I2C_ERROR; }
  for (uint8_t i = 0; i < RESET_TRIES && (status & STATUS_IM_UPDATE); i++)
  {
    HAL_Delay(5);
    if (read_regs(dev, REG_STATUS, &status, 1) != BME280_OK) { return BME280_I2C_ERROR; }
  }
  if (status & STATUS_IM_UPDATE) { return BME280_I2C_ERROR; }

  /* 4. Duzeltme sayilarini oku */
  if (read_calibration(dev) != BME280_OK) { return BME280_I2C_ERROR; }

  /* 5. Olcumu baslat. Nem ayari, ancak CTRL_MEAS yazilinca gecerli olur: sira onemli. */
  if (write_reg(dev, REG_CONFIG, STANDBY_500MS) != BME280_OK) { return BME280_I2C_ERROR; }
  if (write_reg(dev, REG_CTRL_HUM, HUM_X1) != BME280_OK)      { return BME280_I2C_ERROR; }
  if (write_reg(dev, REG_CTRL_MEAS, TEMP_X1_PRESS_X1 | MODE_NORMAL) != BME280_OK) { return BME280_I2C_ERROR; }

  HAL_Delay(20);   /* ilk olcum en fazla yaklasik 10 ms surer */
  return BME280_OK;
}

BME280_Status BME280_Read(BME280_t *dev)
{
  uint8_t d[8];
  int32_t raw_p, raw_t, raw_h, t_fine;

  /* Sekiz byte'i tek seferde oku ki hepsi ayni olcume ait olsun */
  if (read_regs(dev, REG_DATA, d, sizeof(d)) != BME280_OK) { return BME280_I2C_ERROR; }

  raw_p = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);   /* 20 bit */
  raw_t = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);   /* 20 bit */
  raw_h = ((int32_t)d[6] << 8) | d[7];                                  /* 16 bit */

  /* Once sicaklik: digerleri t_fine degerini kullanir */
  dev->temperature_c = (float)compensate_temperature(&dev->calib, raw_t, &t_fine) / 100.0f;
  dev->pressure_hpa  = (float)compensate_pressure(&dev->calib, raw_p, t_fine) / 25600.0f;
  dev->humidity_pct  = (float)compensate_humidity(&dev->calib, raw_h, t_fine) / 1024.0f;
  return BME280_OK;
}
