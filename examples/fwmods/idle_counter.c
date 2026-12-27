/* Harmless IC-7300 1.42 main_idle_loop entry counter. No firmware calls,
 * peripherals, EEPROM or RF/TX access. The linker includes its initial zero. */
#include <stdint.h>
#include "symbols.h"

_Static_assert(MAIN_IDLE_LOOP_ADDR == UINT32_C(0x20052e30), "wrong release symbols");
volatile uint32_t fwmod_idle_entries = 0;

void count_idle_entry(void)
{
    fwmod_idle_entries++;
}
