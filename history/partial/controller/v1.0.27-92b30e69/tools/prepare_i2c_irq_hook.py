"""Generate a checked IDF 5.5.3 ISR hook in the build tree; never edit the SDK.

The stock ISR owns the interrupt. Its first action optionally delegates a
complete small transaction to our board driver. Standard I2C is unchanged when
the board's direct transaction is inactive. No dependence on shared-ISR order.
"""
import hashlib
from pathlib import Path
import sys

EXPECTED = 'ec60ff88f7c922bb16d43b99a006e4e8d7fbaf6d1677737b077e25e05b81294b'
ANCHOR = 'static void i2c_master_isr_handler_default(void *arg)\n{\n'
HOOK = '''/* Board-owned fast transactions share this driver's sole ISR. */
extern bool dumbo_i2c_irq_dispatch(i2c_master_bus_handle_t bus);
bool dumbo_i2c_irq_hook_available(void) { return true; }

static void i2c_master_isr_handler_default(void *arg)
{
    if (dumbo_i2c_irq_dispatch((i2c_master_bus_handle_t)arg)) return;
'''


def prepare(source, target):
    raw = source.read_bytes()
    if hashlib.sha256(raw).hexdigest() != EXPECTED:
        raise RuntimeError('IDF I2C source changed; review IRQ delegation before building')
    text = raw.decode()
    if text.count(ANCHOR) != 1:
        raise RuntimeError('I2C ISR hook anchor is not unique')
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text.replace(ANCHOR, HOOK))


if __name__ == '__main__':
    prepare(Path(sys.argv[1]), Path(sys.argv[2]))
