#include "bitmap_state.hpp"

#include <stdexcept>

#include "protocol.hpp"

namespace robot {

namespace {

constexpr char kBitmapFaces[] = "UFDBLR";  // face / color k+1 of the bitmap format
constexpr char kKociembaFaces[] = "URFDLB";
constexpr int kSquares[8] = {1, 2, 3, 4, 6, 7, 8, 9};  // MSB first

// Index into the Kociemba facelet string of `square` (1..9) on bitmap face f.
int facelet_index(int f, int square) {
    const char face = kBitmapFaces[f];
    int pos = square - 1;
    if (face == 'B') pos = 8 - pos;  // B is upside down in the bitmap net
    return 9 * static_cast<int>(std::string(kKociembaFaces).find(face)) + pos;
}

int hex_value(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

}  // namespace

std::string bitmap_hex_to_facelets(const std::string& hex) {
    if (hex.size() != kBitmapHexDigits)
        throw ProtocolError{"BAD_STATE", "bitmap state has " + std::to_string(hex.size()) + " hex digits, expected " +
                                             std::to_string(kBitmapHexDigits)};
    Bitmaps bm{};
    for (size_t i = 0; i < kBitmapBytes; ++i) {
        const int hi = hex_value(hex[2 * i]), lo = hex_value(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) throw ProtocolError{"BAD_STATE", "bitmap state contains a non-hex character"};
        bm[i] = static_cast<uint8_t>(16 * hi + lo);
    }

    std::string facelets(54, '?');
    for (int f = 0; f < 6; ++f) {
        facelets[facelet_index(f, 5)] = kBitmapFaces[f];  // center
        for (int j = 0; j < 8; ++j) {
            const uint8_t bit = static_cast<uint8_t>(0x80 >> j);
            int color = -1;
            for (int c = 0; c < 6; ++c) {
                if (!(bm[6 * c + f] & bit)) continue;
                if (color >= 0)
                    throw ProtocolError{"BAD_STATE", std::string("square ") + std::to_string(kSquares[j]) +
                                                         " of face " + kBitmapFaces[f] + " has colors " +
                                                         std::to_string(color + 1) + " and " + std::to_string(c + 1)};
                color = c;
            }
            if (color < 0)
                throw ProtocolError{"BAD_STATE", std::string("square ") + std::to_string(kSquares[j]) + " of face " +
                                                     kBitmapFaces[f] + " has no color"};
            facelets[facelet_index(f, kSquares[j])] = kBitmapFaces[color];
        }
    }
    return facelets;
}

Bitmaps facelets_to_bitmaps(const std::string& facelets) {
    if (facelets.size() != 54) throw std::invalid_argument("expected 54 facelets");
    Bitmaps bm{};
    for (int f = 0; f < 6; ++f) {
        for (int j = 0; j < 8; ++j) {
            const auto c = std::string(kBitmapFaces).find(facelets[facelet_index(f, kSquares[j])]);
            if (c == std::string::npos) throw std::invalid_argument("invalid facelet letter");
            bm[6 * c + f] |= static_cast<uint8_t>(0x80 >> j);
        }
    }
    return bm;
}

std::string bitmaps_to_hex(const Bitmaps& bitmaps) {
    static constexpr char kDigits[] = "0123456789abcdef";
    std::string out;
    for (uint8_t b : bitmaps) {
        out += kDigits[b >> 4];
        out += kDigits[b & 0xf];
    }
    return out;
}

}  // namespace robot
