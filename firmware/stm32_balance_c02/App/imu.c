#include "imu.h"
#include "console.h"
#include "main.h"

#define MPU_ADDR_LOW   (0x68u << 1)
#define MPU_ADDR_HIGH  (0x69u << 1)
#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG     0x1A
#define REG_GYRO_CFG   0x1B
#define REG_ACCEL_CFG  0x1C
#define REG_ACCEL_OUT  0x3B
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I   0x75

extern I2C_HandleTypeDef hi2c3;

static uint8_t s_addr;
static uint8_t s_online;
static volatile uint8_t s_tick;

/* 9 SCL pulses + STOP to unstick a slave that holds SDA low. */
void i2c3_bus_recover(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin   = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &g);

    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOC, &g);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++) { __NOP(); }
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    for (volatile int d = 0; d < 200; d++) { __NOP(); }
}

static uint8_t reg_write(uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(&hi2c3, s_addr, reg, I2C_MEMADD_SIZE_8BIT,
                              &val, 1, 5) == HAL_OK);
}

static uint8_t reg_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return (HAL_I2C_Mem_Read(&hi2c3, s_addr, reg, I2C_MEMADD_SIZE_8BIT,
                             buf, len, 5) == HAL_OK);
}

static uint8_t find_imu(uint8_t *who)
{
    static const uint8_t ok[] = {0x68, 0x70, 0x71, 0x73, 0x75};
    uint8_t addrs[2] = {MPU_ADDR_LOW, MPU_ADDR_HIGH};

    for (int a = 0; a < 2; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c3, addrs[a], 2, 10) != HAL_OK) continue;
        s_addr = addrs[a];
        if (!reg_read(REG_WHO_AM_I, who, 1)) continue;
        for (unsigned i = 0; i < sizeof(ok); i++) {
            if (*who == ok[i]) return 1;
        }
    }
    return 0;
}

void imu_init(void)
{
    uint8_t who = 0;
    uint32_t clk_hz = 400000;

    if (!find_imu(&who)) {
        /* 9-pulse bus recovery again, then fallback to 100 kHz Standard Mode. */
        HAL_I2C_DeInit(&hi2c3);
        i2c3_bus_recover();
        hi2c3.Init.ClockSpeed = 100000;
        if (HAL_I2C_Init(&hi2c3) == HAL_OK && find_imu(&who)) {
            clk_hz = 100000;
        } else {
            s_online = 0;
            console_printf("imu: not found (scan for details)\n");
            return;
        }
    }

    s_online = reg_write(REG_PWR_MGMT_1, 0x01)   /* PLL X gyro */
            && reg_write(REG_SMPLRT_DIV, 0x00)   /* 1 kHz internal */
            && reg_write(REG_CONFIG, 0x03)       /* DLPF ~44 Hz */
            && reg_write(REG_GYRO_CFG, 0x08)     /* +-500 dps */
            && reg_write(REG_ACCEL_CFG, 0x00);   /* +-2 g */

    console_printf("imu: addr=0x%02X who=0x%02X i2c=%lukHz %s\n",
                   (unsigned)(s_addr >> 1), who,
                   (unsigned long)(clk_hz / 1000u),
                   s_online ? "ok" : "config-fail");
}

uint8_t imu_present(void)
{
    return s_online;
}

uint8_t imu_read_raw(imu_raw_t *out)
{
    uint8_t b[14];

    if (!s_online) {
        out->ok = 0;
        return 0;
    }

    if (!reg_read(REG_ACCEL_OUT, b, sizeof b)) {
        out->ok = 0;
        return 0;
    }

    out->ax = (int16_t)((b[0]  << 8) | b[1]);
    out->ay = (int16_t)((b[2]  << 8) | b[3]);
    out->az = (int16_t)((b[4]  << 8) | b[5]);
    out->gx = (int16_t)((b[8]  << 8) | b[9]);
    out->gy = (int16_t)((b[10] << 8) | b[11]);
    out->gz = (int16_t)((b[12] << 8) | b[13]);
    out->ok = 1;
    return 1;
}

void imu_i2c_scan(void)
{
    uint8_t found = 0;

    console_printf("i2c3 scan 0x01..0x7F:\n");
    for (uint8_t a = 1; a < 0x80; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c3, (uint16_t)(a << 1), 1, 3) == HAL_OK) {
            console_printf("  found 0x%02X\n", a);
            found++;
        }
    }
    console_printf("i2c3 scan done, %u device(s)\n", found);
}

void imu_tick_isr(void)
{
    s_tick = 1;
}

uint8_t imu_take_tick(void)
{
    if (!s_tick) return 0;
    s_tick = 0;
    return 1;
}
