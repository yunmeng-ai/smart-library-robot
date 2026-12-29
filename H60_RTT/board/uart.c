#include <rtdevice.h>
#include "board.h"

struct h60_uart
{
    struct rt_serial_device serial;
    USART_TypeDef *hw;
    IRQn_Type irq;
    unsigned divider;
};

static struct h60_uart debug = {.hw = USART1, .irq = USART1_IRQn, .divider = 2};
static struct h60_uart link = {.hw = USART3, .irq = USART3_IRQn, .divider = 4};

static rt_err_t configure(struct rt_serial_device *dev, struct serial_configure *cfg)
{
    struct h60_uart *port = (struct h60_uart *)dev;
    if (cfg->baud_rate != H60_BAUD || cfg->data_bits != DATA_BITS_8 ||
        cfg->stop_bits != STOP_BITS_1 || cfg->parity != PARITY_NONE)
        return -RT_EINVAL;
    USART_TypeDef *hw = port->hw;
    uint32_t interrupt = hw->CR1 & USART_CR1_RXNEIE;
    hw->CR1 = 0;
    hw->CR2 = 0;
    hw->CR3 = 0;
    hw->BRR = (SystemCoreClock / port->divider + H60_BAUD / 2) / H60_BAUD;
    hw->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE | interrupt;
    return RT_EOK;
}

static rt_err_t control(struct rt_serial_device *dev, int cmd, void *arg)
{
    struct h60_uart *port = (struct h60_uart *)dev;
    (void)arg;
    switch (cmd)
    {
    case RT_DEVICE_CTRL_SET_INT:
        NVIC_SetPriority(port->irq, 6);
        port->hw->CR1 |= USART_CR1_RXNEIE;
        NVIC_EnableIRQ(port->irq);
        break;
    case RT_DEVICE_CTRL_CLR_INT:
        port->hw->CR1 &= ~USART_CR1_RXNEIE;
        NVIC_DisableIRQ(port->irq);
        break;
    default: return -RT_ENOSYS;
    }
    return RT_EOK;
}

static int send_char(struct rt_serial_device *dev, char ch)
{
    USART_TypeDef *hw = ((struct h60_uart *)dev)->hw;
    while (!(hw->SR & USART_SR_TXE)) {}
    hw->DR = (uint8_t)ch;
    return 1;
}

static int read_char(struct rt_serial_device *dev)
{
    USART_TypeDef *hw = ((struct h60_uart *)dev)->hw;
    return hw->SR & USART_SR_RXNE ? (int)(hw->DR & 0xffu) : -1;
}

#if defined(H60_X5_BUILD) || defined(H60_LINK_BUILD) || defined(H60_QEMU)
#include "x5_link.h"

/* UART3 has exactly one TX producer. A 26-byte reply takes about 2.26 ms
 * at 115200 8N1. Never spin on TXE or wait for space in the 10 ms loop. */
static uint8_t x5_tx[X5_REPLY];
static volatile unsigned x5_next, x5_rx_errors;
static unsigned x5_tx_errors;
#ifdef H60_MOTOR_BENCH
/* Only a fresh simulated board may clear latched UART faults. */
void h60_test_uart_reset(void)
{
    USART3->CR1 = USART3->SR = 0;
    x5_next = x5_rx_errors = x5_tx_errors = 0;
}
#endif

unsigned h60_x5_uart_errors(void)
{
    return x5_rx_errors + x5_tx_errors;
}

int h60_x5_transmit(const uint8_t *reply)
{
    if (USART3->CR1 & USART_CR1_TXEIE)
    {
        ++x5_tx_errors;
        return 0;
    }
    for (unsigned i = 0; i < X5_REPLY; ++i) x5_tx[i] = reply[i];
    x5_next = 0;
    __DMB();
    USART3->CR1 |= USART_CR1_TXEIE;
    return 1;
}
#endif

static void receive(struct h60_uart *port)
{
    rt_interrupt_enter();
    uint32_t sr = port->hw->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        (void)port->hw->DR;
#if defined(H60_X5_BUILD) || defined(H60_LINK_BUILD) || defined(H60_QEMU)
        if (port == &link) ++x5_rx_errors;
#endif
    }
    else if (sr & USART_SR_RXNE)
        rt_hw_serial_isr(&port->serial, RT_SERIAL_EVENT_RX_IND);
#if defined(H60_X5_BUILD) || defined(H60_LINK_BUILD) || defined(H60_QEMU)
    /* Handle simultaneous RX first. A read of DR must precede the write. */
    if (port == &link && (sr & USART_SR_TXE) && (USART3->CR1 & USART_CR1_TXEIE))
    {
        USART3->DR = x5_tx[x5_next++];
        if (x5_next == X5_REPLY) USART3->CR1 &= ~USART_CR1_TXEIE;
    }
#endif
    rt_interrupt_leave();
}

void USART1_IRQHandler(void) { receive(&debug); }
void USART3_IRQHandler(void) { receive(&link); }

static const struct rt_uart_ops ops = {configure, control, send_char, read_char, RT_NULL};

static void register_uart(struct h60_uart *port, const char *name)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = H60_BAUD;
    port->serial.config = config;
    port->serial.ops = &ops;
    rt_hw_serial_register(&port->serial, name,
                          RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_INT_RX, port);
}

void h60_uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    h60_af(GPIOA, 9, 7); h60_af(GPIOA, 10, 7);
    h60_af(GPIOD, 8, 7); h60_af(GPIOD, 9, 7);
    register_uart(&debug, "uart1");
    register_uart(&link, "uart3");
}
