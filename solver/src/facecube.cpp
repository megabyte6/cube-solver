#include "twophase/facecube.hpp"

#include "twophase/cubiecube.hpp"

namespace twophase {

FaceCube::FaceCube() {
    for (int i = 0; i < 54; ++i) f[i] = static_cast<uint8_t>(i / 9);
}

std::optional<std::string> FaceCube::from_string(const std::string& s) {
    if (s.size() < 54) return "Error: Cube definition string " + s + " contains less than 54 facelets.";
    if (s.size() > 54) return "Error: Cube definition string " + s + " contains more than 54 facelets.";

    int cnt[6] = {};
    for (int i = 0; i < 54; ++i) {
        int c = -1;
        switch (s[string_index(i)]) {
            case 'U': c = U; break;
            case 'R': c = R; break;
            case 'F': c = F; break;
            case 'D': c = D; break;
            case 'L': c = L; break;
            case 'B': c = B; break;
            default: break;  // ignored: facelet unchanged, not counted
        }
        if (c >= 0) {
            f[i] = static_cast<uint8_t>(c);
            ++cnt[c];
        }
    }
    for (int c : cnt) {
        if (c != 9) {
            return "Error: Cube definition string " + s +
                   " does not contain exactly 9 facelets of each color.";
        }
    }
    return std::nullopt;
}

std::string FaceCube::to_string() const {
    std::string s(54, ' ');
    for (int i = 0; i < 54; ++i) s[string_index(i)] = "URFDLB"[f[i]];
    return s;
}

std::string FaceCube::to_2dstring() const {
    // Same net as the string layout: U, then L F R, then D, then B (upside down).
    const std::string s = to_string();
    auto row = [&](int block, int r) { return s.substr(9 * block + 3 * r, 3); };
    enum { kU, kF, kD, kB, kL, kR };  // blocks of the string
    std::string out;
    for (int r = 0; r < 3; ++r) out += "   " + row(kU, r) + "\n";
    for (int r = 0; r < 3; ++r) out += row(kL, r) + row(kF, r) + row(kR, r) + "\n";
    for (int r = 0; r < 3; ++r) out += "   " + row(kD, r) + "\n";
    for (int r = 0; r < 3; ++r) out += "   " + row(kB, r) + "\n";
    return out;
}

CubieCube FaceCube::to_cubie_cube() const {
    CubieCube cc;
    cc.cp.fill(-1);
    cc.ep.fill(-1);

    for (int i = 0; i < 8; ++i) {
        const uint8_t* fac = cornerFacelet[i];
        int ori = 0;
        for (; ori < 3; ++ori) {
            if (f[fac[ori]] == U || f[fac[ori]] == D) break;
        }
        if (ori == 3) ori = 2;  // mirrors the fall-through of the Python for loop
        const uint8_t col1 = f[fac[(ori + 1) % 3]];
        const uint8_t col2 = f[fac[(ori + 2) % 3]];
        for (int j = 0; j < 8; ++j) {
            if (cornerColor[j][1] == col1 && cornerColor[j][2] == col2) {
                cc.cp[i] = static_cast<int8_t>(j);
                cc.co[i] = static_cast<int8_t>(ori);
                break;
            }
        }
    }

    for (int i = 0; i < 12; ++i) {
        const uint8_t a = f[edgeFacelet[i][0]];
        const uint8_t b = f[edgeFacelet[i][1]];
        for (int j = 0; j < 12; ++j) {
            if (a == edgeColor[j][0] && b == edgeColor[j][1]) {
                cc.ep[i] = static_cast<int8_t>(j);
                cc.eo[i] = 0;
                break;
            }
            if (a == edgeColor[j][1] && b == edgeColor[j][0]) {
                cc.ep[i] = static_cast<int8_t>(j);
                cc.eo[i] = 1;
                break;
            }
        }
    }
    return cc;
}

}  // namespace twophase
