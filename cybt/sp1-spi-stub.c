/* unreachable spi stubs for uart-only builds
 * excludes wiced_spi_lib.a and spiffy_lib.a to keep rom patches at 125/128
 */
#include <stdint.h>

uint8_t spi_get_mode(void)
{
    return 0U;
}

uint32_t spi_slave_tx_data(void *buf, uint32_t len)
{
    (void)buf;
    (void)len;
    return 0U;
}

void wiced_trans_spi_init(const void *cfg)
{
    (void)cfg;
}

void wiced_trans_spi_register_data_received_cb(void *cb)
{
    (void)cb;
}
