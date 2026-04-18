#ifndef __DHT11_H
#define __DHT11_H

#include "main.h"
#include <stdint.h>

void DHT11_Init(void);
uint8_t DHT11_Read_Data(uint8_t *temp, uint8_t *humi);

/* ===== ������RTOS ��������ӿ� ===== */
void DHT11_CacheInit(void);
uint8_t DHT11_CacheUpdate(void);                 /* ��һ�δ����������»��棬����0�ɹ�/1ʧ�� */
uint8_t DHT11_CacheGet(uint8_t *temp, uint8_t *humi); /* �ӻ���ȡ���ݣ�����1��ʾ������Ч */

#endif
