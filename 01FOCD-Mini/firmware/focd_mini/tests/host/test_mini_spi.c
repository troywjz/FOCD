#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bench_safety.h"
#include "mini_spi.h"

/* Same HAL types and production transaction sequence; no physical bus. */
static GPIO_TypeDef a, b;
static SPI_TypeDef spi;
SPI_HandleTypeDef hspi1;
static struct {
  unsigned isr, masked, calls, configs, selects, cycles, last_edge;
  unsigned init_fail, timeout, conflict, bad_clock, stuck, lost_guard, crc_error;
  unsigned drop_cs, drop_clock, io_error, por_check, bad_register, writes;
  unsigned sync, ignore_gain;
  uint8_t regs[9];
  uint32_t hz;
  bool permitted, slow;
} sim;

#undef GPIOA
#undef GPIOB
#undef SPI1
#undef __NOP
#undef __DSB
#undef __HAL_RCC_SPI1_IS_CLK_ENABLED
#define GPIOA (&a)
#define GPIOB (&b)
#define SPI1 (&spi)
#define __NOP() (++sim.cycles)
#define __DSB() ((void)0)
#define __get_IPSR() sim.isr
#define __get_PRIMASK() sim.masked
#define __get_BASEPRI() 0U
#define __get_FAULTMASK() 0U
#define __HAL_RCC_SPI1_IS_CLK_ENABLED() 1
#include "../../Core/Src/mini_spi.c"
volatile BoardCheck board_check;

uint32_t HAL_GetTick(void) { return 51U; }
void HAL_Delay(uint32_t ms) { assert(ms == 1U); }
bool BenchSafety_DiagnosticsAllowed(uint32_t now_ms) { return sim.permitted && now_ms == 51U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return sim.hz; }

void HAL_GPIO_WritePin(GPIO_TypeDef *gpio, uint16_t pin, GPIO_PinState value)
{
  assert(gpio == GPIOA); /* The only legal writes here are to the two CS lines. */
  if (value == GPIO_PIN_SET)
  {
    assert(pin == CS_BOTH);
    if (a.ODR != CS_BOTH) assert(sim.cycles - sim.last_edge >= 72U);
    a.ODR = CS_BOTH;
  }
  else
  {
    assert(a.ODR == CS_BOTH && a.IDR == CS_BOTH);
    assert(pin == ENC_CS_Pin || pin == DRV_CS_Pin);
    assert(sim.cycles - sim.last_edge >= 72U);
    assert((spi.CR1 & SPI_CR1_SPE) && sim.permitted);
    a.ODR &= ~pin;
    ++sim.selects;
  }
  a.IDR = sim.conflict && sim.selects ? 0U : a.ODR;
  sim.last_edge = sim.cycles;
}

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h)
{
  assert(h == &hspi1 && a.IDR == CS_BOTH && a.ODR == CS_BOTH);
  assert(sim.cycles - sim.last_edge >= 72U);
  if (++sim.configs == sim.init_fail) return HAL_ERROR;
  assert(h->Init.BaudRatePrescaler == (h->Init.DataSize==SPI_DATASIZE_8BIT && !(sim.slow && sim.configs==2) ?
       SPI_BAUDRATEPRESCALER_8 : SPI_BAUDRATEPRESCALER_16));
  spi.CR1 = h->Init.Mode | h->Init.NSS | h->Init.DataSize | h->Init.CLKPhase |
            h->Init.CLKPolarity | h->Init.BaudRatePrescaler | h->Init.FirstBit;
  b.IDR = (h->Init.CLKPolarity == SPI_POLARITY_HIGH) ^ sim.bad_clock ? GPIO_PIN_3 : 0U;
  b.IDR |= GPIO_PIN_4;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx,
                                         uint8_t *rx, uint16_t count, uint32_t timeout)
{
  assert(h == &hspi1 && timeout == 2U && sim.cycles - sim.last_edge >= 72U);
  const uint32_t selected = a.ODR;
  Mt6701Sample nested;
  assert(MiniSpi_ReadEncoder(&nested) == MINI_SPI_BUSY && a.ODR == selected);
  ++sim.calls;
  assert(sim.calls == sim.selects && a.IDR == selected);
  if (selected == DRV_CS_Pin) /* ENC_CS low, U5 enabled */
  {
    assert(h->Init.DataSize == SPI_DATASIZE_8BIT && count == 3U);
    assert(h->Init.CLKPolarity == SPI_POLARITY_LOW && h->Init.CLKPhase == SPI_PHASE_2EDGE);
    assert(tx[0] == 255 && tx[1] == 255 && tx[2] == 255);
    rx[0] = 0x48; rx[1] = 0xD0; rx[2] = 0x12U ^ sim.crc_error;
  }
  else
  {
    assert(selected == ENC_CS_Pin && h->Init.DataSize == SPI_DATASIZE_16BIT && count == 1U);
    assert(h->Init.CLKPolarity == SPI_POLARITY_LOW && h->Init.CLKPhase == SPI_PHASE_2EDGE);
    uint16_t cmd;
    memcpy(&cmd, tx, sizeof cmd);
    if (sim.sync)
    {
      unsigned addr = (cmd >> 9) & 63U;
      assert(addr < 9);
      unsigned parity = 0;
      for (uint16_t x = cmd; x; x >>= 1) parity ^= x & 1U;
      assert(!parity);
      uint16_t reply = ((uint16_t)sim.regs[0] << 8) | sim.regs[addr];
      memcpy(rx, &reply, 2);
      if (!(cmd & 0x8000U))
      {
        ++sim.writes;
        assert(addr == 3 || sim.regs[3] == 3);
        assert(addr == 3 || addr == 4 || addr == 7);
        if (addr == 4 && (cmd & 1)) sim.regs[0] = 9;
        if (addr != 7 || !sim.ignore_gain)
          sim.regs[addr] = (uint8_t)(addr == 4 ? (cmd & 0xFE) : cmd);
      }
      return HAL_OK;
    }
    if (sim.por_check)
    {
      static const uint16_t requests[] = {0x8100,0x8200,0x8400,0x8800,0x8B00,
                                          0x8700,0x0603,0x8700,0x0861,0x0606,0x8700};
      static const uint16_t replies[] = {0x0101,0x0100,0x0100,0x0160,0x0146,
                                         0x0100,0x0100,0x0103,0x0160,0x0803,0x0806};
      unsigned j = sim.calls - 1U;
      if (sim.bad_register == 8 && j >= 8) ++j;
      assert(j < 11 && cmd == requests[j]);
      if (!(cmd & 0x8000U)) ++sim.writes;
      uint16_t data = replies[j] ^ (sim.bad_register == sim.calls);
      memcpy(rx, &data, sizeof data);
      return HAL_OK;
    }
    const unsigned addr = (cmd >> 9) & 63U;
    assert((cmd & 0x80FFU) == 0x8000U && addr == sim.calls - 1U && addr <= 2U);
    unsigned parity = 0;
    for (; cmd; cmd >>= 1) parity ^= cmd & 1U;
    assert(parity == 0U);
    const uint16_t word = addr == 0U ? 0x0808U : 0x0800U;
    memcpy(rx, &word, sizeof word);
  }
  if (sim.stuck) spi.SR = SPI_SR_BSY;
  if (sim.lost_guard) sim.permitted = false;
  if (sim.drop_cs) a.IDR = CS_BOTH;
  if (sim.drop_clock) b.IDR ^= GPIO_PIN_3;
  if (sim.io_error) return HAL_ERROR;
  if (sim.timeout == sim.calls) return HAL_TIMEOUT;
  return HAL_OK;
}

static void fixture(void)
{
  bus = IDLE;
  memset(&sim, 0, sizeof sim);
  sim.hz = 72000000U;
  sim.permitted = true;
  a.IDR = a.ODR = CS_BOTH;
  spi = (SPI_TypeDef){0};
  hspi1 = (SPI_HandleTypeDef){
    .Instance = SPI1, .State = HAL_SPI_STATE_READY,
    .Init = {.Mode = SPI_MODE_MASTER, .NSS = SPI_NSS_SOFT}
  };
}

static void test_normal(void)
{
  fixture();
  Drv8316Status driver;
  Mt6701Sample enc;
  assert(MiniSpi_ReadDriver(&driver) == MINI_SPI_OK);
  assert(driver.ic_status == 8U && sim.calls == 3 && a.ODR == CS_BOTH);
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_OK);
  assert(enc.angle == 0x1234 && sim.calls == 4 && sim.configs == 3);
  assert(hspi1.Init.DataSize == SPI_DATASIZE_16BIT && a.ODR == CS_BOTH);
  sim.crc_error = 1;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_CRC && enc.angle == 0);
  assert(sim.calls == 5 && bus == IDLE && a.ODR == CS_BOTH);
}

static void test_preconditions(void)
{
  fixture();
  Mt6701Sample enc = {.angle = 123};
  assert(MiniSpi_ReadDriver(NULL) == MINI_SPI_INVALID);
  assert(MiniSpi_ReadEncoder(NULL) == MINI_SPI_INVALID);
  sim.permitted = false;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_UNSAFE && !enc.angle);
  sim.permitted = true;
  sim.isr = 1;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_UNSAFE);
  sim.isr = 0;
  sim.masked = 1;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_UNSAFE);
  sim.masked = 0;
  sim.hz = 36000000;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_CONFIG);
  sim.hz = 72000000;
  spi.SR = SPI_SR_BSY;
  assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_BUSY);
  assert(!sim.configs && !sim.calls && !sim.selects && bus == IDLE);
}

static void test_failures(void)
{
  Drv8316Status driver;
  Mt6701Sample enc;
  for (unsigned i = 1; i <= 3; ++i)
  {
    fixture();
    driver.ic_status = 8U;
    sim.timeout = i;
    assert(MiniSpi_ReadDriver(&driver) == MINI_SPI_TIMEOUT);
    assert(!driver.ic_status && !driver.sdo_status[0]);
    assert(MiniSpi_ReadEncoder(&enc) == MINI_SPI_LOCKED);
    assert(sim.calls == i && a.ODR == CS_BOTH);
  }
  for (unsigned i = 0; i < 11; ++i)
  {
    fixture();
    MiniSpiResult expected = MINI_SPI_CONFIG;
    switch (i)
    {
      case 0: sim.init_fail = 1; break;
      case 1: sim.init_fail = 2; break; /* DRV idle restore fails after valid SSI. */
      case 2: sim.bad_clock = 1; break;
      case 3: sim.conflict = 1; expected = MINI_SPI_SELECT; break;
      case 4: sim.stuck = 1; expected = MINI_SPI_IO; break;
      case 5: sim.lost_guard = 1; expected = MINI_SPI_UNSAFE; break;
      case 6: sim.timeout = 1; expected = MINI_SPI_TIMEOUT; break;
      case 7: hspi1.Init.FirstBit = SPI_FIRSTBIT_LSB; break;
      case 8: sim.drop_cs = 1; expected = MINI_SPI_SELECT; break;
      case 9: sim.drop_clock = 1; expected = MINI_SPI_IO; break;
      case 10: sim.io_error = 1; expected = MINI_SPI_IO; break;
    }
    enc.angle = 1234U;
    assert(MiniSpi_ReadEncoder(&enc) == expected && !enc.angle);
    assert(a.ODR == CS_BOTH && bus == LOCKED);
    const unsigned calls = sim.calls;
    assert(MiniSpi_ReadDriver(&driver) == MINI_SPI_LOCKED && sim.calls == calls);
    if (sim.conflict || sim.bad_clock) assert(!sim.calls);
  }
}

static void test_por_gate(void)
{
  for (unsigned bad = 0; bad <= 6; ++bad)
  {
    fixture();
    sim.por_check = 1;
    sim.bad_register = bad;
    assert(BoardCheck_ClearPor() == (bad ? MINI_SPI_UNSAFE : MINI_SPI_OK));
    assert(sim.writes == (bad ? 0U : 3U));
    assert(a.ODR == CS_BOTH);
  }
  fixture();
  sim.por_check = 1;
  sim.bad_register = 8;
  assert(BoardCheck_ClearPor() == MINI_SPI_UNSAFE && sim.writes == 2);
  assert(board_check.lock_final == 0x0806U);
  fixture();
  sim.permitted = false;
  assert(BoardCheck_ClearPor() == MINI_SPI_UNSAFE && !sim.writes && !sim.calls);
}

static void test_sync_driver(void)
{
  uint32_t initial[9], after[9];
  /* Preserve cold NPOR clear and unsafe-status/mode regression coverage. */
  for(unsigned scenario=1;scenario<=3;scenario++)
  {
    fixture();sim.sync=1;
    const uint8_t initial_regs[9]={9,0,0,6,0x60,0x46,0x10,0,0};
    memcpy(sim.regs,initial_regs,sizeof initial_regs);
    if(scenario==1){sim.regs[0]=1;sim.regs[3]=0;}
    if(scenario==2)sim.regs[1]=1;
    if(scenario==3)sim.regs[4]=0x66;
    MiniSpiResult rc=MiniSpi_SyncDriver(initial,after,300);
    if(scenario==1)assert(rc==MINI_SPI_OK&&sim.writes==4&&after[0]==0x909U);
    else assert(rc==MINI_SPI_UNSAFE&&!sim.writes);
  }
  static const uint16_t gains[4]={150,300,600,1200};
  static const uint8_t words[4]={0x00,0x01,0x02,0x03};
  for (unsigned desired = 0; desired < 4; ++desired)
  {
    fixture();
    sim.sync = 1;
    const uint8_t regs[9] = {9,0,0,6,0x60,0x46,0x10,0,0};
    memcpy(sim.regs, regs, sizeof regs);
    assert(MiniSpi_SyncDriver(initial, after, gains[desired])==MINI_SPI_OK);
    assert(sim.writes==4&&after[3]==0x906&&after[4]==0x964&&after[7]==(0x900U|words[desired]));
    assert(MiniSpi_SyncDriver(initial, after, gains[desired])==MINI_SPI_OK&&sim.writes==4);
    assert(a.ODR == CS_BOTH);
  }
  for(unsigned code=0;code<4;code++)
  {
    fixture();sim.sync=1;
    const uint8_t regs[9]={9,0,0,6,0x64,0x46,0x10,code,0};memcpy(sim.regs,regs,sizeof regs);
    assert(MiniSpi_SyncDriver(initial,after,gains[code])==MINI_SPI_OK&&sim.writes==0);
  }
  /* Migrate old 300 mV/A state to 1200 and back while retaining 3x mode. */
  for(unsigned direction=0;direction<2;direction++)
  {
    fixture();sim.sync=1;
    const uint8_t regs[9]={9,0,0,6,0x64,0x46,0x10,direction?3:1,0};memcpy(sim.regs,regs,sizeof regs);
    assert(MiniSpi_SyncDriver(initial,after,direction?300:1200)==MINI_SPI_OK);
    assert(sim.writes==4&&after[7]==(direction?0x901U:0x903U));
  }
  /* Reset-mode 0x60 is accepted only at gain zero. */
  fixture();sim.sync=1;
  const uint8_t reset_bad[9]={9,0,0,6,0x60,0x46,0x10,1,0};memcpy(sim.regs,reset_bad,sizeof reset_bad);
  assert(MiniSpi_SyncDriver(initial,after,300)==MINI_SPI_UNSAFE&&!sim.writes);
  fixture();sim.sync=1;
  const uint8_t regs[9]={9,0,0,6,0x60,0x46,0x10,0,0};memcpy(sim.regs,regs,sizeof regs);
  sim.ignore_gain=1;
  assert(MiniSpi_SyncDriver(initial,after,1200)==MINI_SPI_CONFIG&&sim.regs[3]==6&&bus==LOCKED);
  fixture();
  assert(MiniSpi_SyncDriver(NULL,after,300)==MINI_SPI_INVALID&&!sim.calls&&!sim.writes);
  assert(MiniSpi_SyncDriver(initial,NULL,300)==MINI_SPI_INVALID&&!sim.calls&&!sim.writes);
  assert(MiniSpi_SyncDriver(initial,after,0)==MINI_SPI_INVALID&&!sim.calls&&!sim.writes);
  assert(MiniSpi_SyncDriver(initial,after,900)==MINI_SPI_INVALID&&!sim.calls&&!sim.writes);
}

int main(void)
{
  volatile uint32_t raw[16]={0};
  fixture();sim.slow=true;
  assert(MiniSpi_InhibitedRead(raw,true)==MINI_SPI_OK && bus==IDLE && sim.calls==16);
  assert(raw[0]==0x48D012U && raw[15]==raw[0] && a.ODR==CS_BOTH);
  fixture();sim.slow=true;sim.lost_guard=1;
  assert(MiniSpi_InhibitedRead(raw,true)==MINI_SPI_UNSAFE && bus==LOCKED && sim.calls==1);
  fixture();
  assert(MiniSpi_InhibitedRead(raw,false)==MINI_SPI_OK && bus==IDLE && sim.calls==16);
  fixture();sim.timeout=3;
  assert(MiniSpi_InhibitedRead(raw,false)==MINI_SPI_TIMEOUT && bus==LOCKED && sim.calls==3);
  fixture();
  assert(MiniSpi_StreamBegin()==MINI_SPI_OK);
  assert((SPI1->CR1&SPI_CR1_BR)==SPI_BAUDRATEPRESCALER_8);
  assert(MiniSpi_StreamEnd()==MINI_SPI_OK);
  assert((SPI1->CR1&SPI_CR1_BR)==SPI_BAUDRATEPRESCALER_16);
  fixture();
  assert(MiniSpi_StreamBegin()==MINI_SPI_OK);
  SPI1->CR1=(SPI1->CR1&~SPI_CR1_BR)|SPI_BAUDRATEPRESCALER_16;
  uint8_t rx[3];
  assert(MiniSpi_StreamRead(rx)==MINI_SPI_CONFIG);
  assert(MiniSpi_StreamEnd()==MINI_SPI_CONFIG);
  test_sync_driver();
  test_por_gate();
  test_normal();
  test_preconditions();
  test_failures();
  puts("PASS: CS exclusion, mode/width, read parity, reentry, timeout, lockout and restore");
}
