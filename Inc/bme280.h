/* BME280 sicaklik, nem ve basinc sensoru - I2C surucusu */
#ifndef BME280_H
#define BME280_H

#include "main.h"

/* Fonksiyonlarin dondurdugu sonuc */
typedef enum
{
  BME280_OK = 0,        /* her sey yolunda */
  BME280_NOT_FOUND,     /* 0x76 ve 0x77 adreslerinde cevap yok: kablolari kontrol et */
  BME280_WRONG_CHIP,    /* cevap var ama BME280 degil (chip_id 0x58 ise BMP280'dir) */
  BME280_I2C_ERROR      /* okuma veya yazma yarida kaldi */
} BME280_Status;

/* Fabrikada olculup sensorun icine yazilan duzeltme sayilari.
   Her sensorde farklidir, isimleri datasheet ile aynidir. */
typedef struct
{
  uint16_t T1;
  int16_t  T2, T3;
  uint16_t P1;
  int16_t  P2, P3, P4, P5, P6, P7, P8, P9;
  uint8_t  H1;
  int16_t  H2;
  uint8_t  H3;
  int16_t  H4, H5;
  int8_t   H6;
} BME280_Calib;

typedef struct
{
  I2C_HandleTypeDef *i2c;   /* hangi I2C hatti */
  uint8_t address;          /* bulunan 7 bitlik adres: 0x76 veya 0x77 */
  uint8_t chip_id;          /* BME280 icin 0x60 (ondalik 96) olmali */
  BME280_Calib calib;

  float temperature_c;      /* sicaklik, santigrat derece */
  float humidity_pct;       /* bagil nem, yuzde */
  float pressure_hpa;       /* basinc, hPa */
} BME280_t;

/* Sensoru bulur, duzeltme sayilarini okur ve olcumu baslatir */
BME280_Status BME280_Init(BME280_t *dev, I2C_HandleTypeDef *i2c);

/* Son olcumu okur ve dev icindeki uc degeri gunceller */
BME280_Status BME280_Read(BME280_t *dev);

#endif /* BME280_H */
