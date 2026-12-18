#include "atom_bios.hpp"
#include <cstddef>
using namespace pectin::pci;
extern "C" {
uint32_t sim_rd(void *, uint32_t);
void sim_wr(void *, uint32_t, uint32_t);
void *sim_atom_create(uint8_t *bios, size_t n) {
    atom::Card c{nullptr, sim_rd, sim_wr};
    return atom::parse(c, bios, uint32_t(n));
}
int sim_atom_exec(void *a, int index, uint32_t *p, int n) { return atom::execute_table((atom::Context *)a, index, p, n); }
int sim_atom_data(void *a, int index, uint16_t *o, uint16_t *s, uint8_t *f, uint8_t *c) {
    return atom::data_table((atom::Context *)a, index, o, s, f, c);
}
int sim_atom_cmd(void *a, int index, uint8_t *f, uint8_t *c) { return atom::command_revision((atom::Context *)a, index, f, c); }
}
