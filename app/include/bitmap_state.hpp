// Cube state as color bitmaps: the format the Python side sends with SOLVE.
//
// 36 bytes = 6 colors x 6 faces, sent as 72 hex digits. Color 1's six bytes
// come first, then color 2's, and so on. Within a color, the bytes are for
// faces 1..6 = U F D B L R. Color k is the color of face k's center.
//
// Each byte is a bitmap of the face's 8 non-center squares: bit 7 (MSB) is
// square 1, then squares 2, 3, 4, 6, 7, 8, and bit 0 is square 9. Squares are
// numbered 1..9 left to right, top to bottom, as each face appears in this net:
//
//          U
//       L  F  R
//          D
//          B        <- B hangs below D, so it is upside down
//
// The centers are fixed, so they are not sent. The 54-letter facelet string
// uses the same layout (face order and square numbering).
#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace robot {

inline constexpr size_t kBitmapBytes = 36;
inline constexpr size_t kBitmapHexDigits = 2 * kBitmapBytes;

using Bitmaps = std::array<uint8_t, kBitmapBytes>;

// Parse 72 hex digits (either case) into bitmaps and convert them to a
// 54-letter facelet string (face order U F D B L R). Throws ProtocolError{BAD_STATE} if the
// text isn't 72 hex digits, or if a square has no color or several colors.
// Does not check the color counts or solvability.
std::string bitmap_hex_to_facelets(const std::string& hex);

// Inverse of the above (for tests and tools). `facelets` must be 54 letters
// from UFDBLR with the correct centers.
Bitmaps facelets_to_bitmaps(const std::string& facelets);
std::string bitmaps_to_hex(const Bitmaps& bitmaps);

}  // namespace robot
