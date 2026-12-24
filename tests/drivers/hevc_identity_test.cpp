// Which boards may use the HEVC decoder, judged by their real device trees.
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <vector>
#include "identity_guard.hpp"

int main(int count, char **arguments) {
    if (count != 2) return 2;
    std::ifstream file(arguments[1], std::ios::binary);
    const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(file)), {});
    const pectin::hevc::Tree tree{bytes.data(), static_cast<uint32_t>(bytes.size())};
    std::puts(tree.observe() == 4095u && pectin::hevc::identity_tree(tree) ? "accepted" : "refused");
}
