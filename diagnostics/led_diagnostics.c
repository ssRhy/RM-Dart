#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

#define LED_PERIOD_MIN_MS 200u
#define LED_PERIOD_MAX_MS 5000u
#define LED_PERIOD_DEFAULT_MS 1000u
#define REPORT_INTERVAL_MS 250u

extern USBD_HandleTypeDef hUsbDeviceFS;
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;

static volatile uint32_t ledPeriodMs = LED_PERIOD_DEFAULT_MS;
static uint8_t rxPacket[CDC_DATA_FS_OUT_PACKET_SIZE];
static uint8_t txReport[24];
static char rxLine[8];
static size_t rxLength;
static bool discardLine;

static int8_t CdcInit(void)
{
    rxLength = 0;
    discardLine = false;
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, txReport, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rxPacket);
    return USBD_OK;
}

static int8_t CdcDeinit(void)
{
    return USBD_OK;
}

static int8_t CdcControl(uint8_t command, uint8_t *data, uint16_t length)
{
    static uint8_t lineCoding[] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};

    if (length == sizeof(lineCoding)) {
        if (command == CDC_SET_LINE_CODING) memcpy(lineCoding, data, sizeof(lineCoding));
        if (command == CDC_GET_LINE_CODING) memcpy(data, lineCoding, sizeof(lineCoding));
    }
    return USBD_OK;
}

static void ApplyPeriod(void)
{
    if (rxLength < 7 || memcmp(rxLine, "LED ", 4) != 0) return;

    uint32_t period = 0;
    for (size_t i = 4; i < rxLength; ++i) {
        if (rxLine[i] < '0' || rxLine[i] > '9') return;
        period = period * 10u + (uint32_t)(rxLine[i] - '0');
    }

    if (period >= LED_PERIOD_MIN_MS && period <= LED_PERIOD_MAX_MS) ledPeriodMs = period;
}

static int8_t CdcReceive(uint8_t *data, uint32_t *length)
{
    for (uint32_t i = 0; i < *length; ++i) {
        if (data[i] == '\n') {
            if (!discardLine) ApplyPeriod();
            rxLength = 0;
            discardLine = false;
        } else if (rxLength < sizeof(rxLine)) {
            rxLine[rxLength++] = (char)data[i];
        } else {
            discardLine = true;
        }
    }

    return (int8_t)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {
    CdcInit,
    CdcDeinit,
    CdcControl,
    CdcReceive,
};

static void ReportPeriod(uint32_t period)
{
    char message[sizeof(txReport)];
    const int length = snprintf(message, sizeof(message), "C-LED-DIAG %lu\n", (unsigned long)period);

    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc && cdc->TxState == 0) {
        memcpy(txReport, message, (size_t)length);
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, txReport, (uint16_t)length);
        USBD_CDC_TransmitPacket(&hUsbDeviceFS);
    }
    __enable_irq();
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef oscillator = {0};
    RCC_ClkInitTypeDef clock = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    oscillator.HSEState = RCC_HSE_ON;
    oscillator.PLL.PLLState = RCC_PLL_ON;
    oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    oscillator.PLL.PLLM = 6;
    oscillator.PLL.PLLN = 168;
    oscillator.PLL.PLLP = RCC_PLLP_DIV2;
    oscillator.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) Error_Handler();

    clock.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV4;
    clock.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    __HAL_RCC_GPIOH_CLK_ENABLE();
    GPIO_InitTypeDef led = {0};
    led.Pin = LED_B_Pin;
    led.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(LED_B_GPIO_Port, &led);
    MX_USB_DEVICE_Init();

    uint32_t phaseStart = HAL_GetTick();
    uint32_t lastReport = phaseStart;
    uint32_t activePeriod = ledPeriodMs;

    while (true) {
        const uint32_t now = HAL_GetTick();
        const uint32_t period = ledPeriodMs;
        if (activePeriod != period) {
            activePeriod = period;
            phaseStart = now;
        }

        const bool on = (now - phaseStart) % activePeriod < activePeriod / 2u;
        HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        if (now - lastReport >= REPORT_INTERVAL_MS) {
            lastReport = now;
            ReportPeriod(activePeriod);
        }
        __WFI();
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
}

void Error_Handler(void)
{
    __disable_irq();
    while (true) { }
}
