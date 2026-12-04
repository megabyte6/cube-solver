// Minimal dependency-free test framework (works for native and cross builds alike).
#pragma once

#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace tf {

struct TestCase {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline void fail(const char* file, int line, const std::string& msg) {
    ++failures();
    std::cerr << "  " << file << ":" << line << ": FAILED: " << msg << "\n";
}

inline int run_all(int argc, char** argv) {
    const std::string filter = argc > 1 ? argv[1] : "";
    int failed_tests = 0, run = 0;
    for (const auto& t : registry()) {
        if (!filter.empty() && std::string(t.name).find(filter) == std::string::npos) continue;
        ++run;
        const int before = failures();
        std::cout << "[ RUN  ] " << t.name << std::endl;
        try {
            t.fn();
        } catch (const std::exception& e) {
            fail(__FILE__, __LINE__, std::string("uncaught exception: ") + e.what());
        }
        const bool ok = failures() == before;
        if (!ok) ++failed_tests;
        std::cout << (ok ? "[  OK  ] " : "[ FAIL ] ") << t.name << std::endl;
    }
    std::cout << run - failed_tests << "/" << run << " tests passed\n";
    return failed_tests == 0 ? 0 : 1;
}

}  // namespace tf

#define TF_CAT2(a, b) a##b
#define TF_CAT(a, b) TF_CAT2(a, b)

#define TEST(name)                                                    \
    static void name();                                               \
    static const ::tf::Registrar TF_CAT(tf_reg_, name)(#name, name); \
    static void name()

#define CHECK(cond)                                         \
    do {                                                    \
        if (!(cond)) ::tf::fail(__FILE__, __LINE__, #cond); \
    } while (0)

#define CHECK_EQ(a, b)                                                                     \
    do {                                                                                   \
        const auto& tf_a = (a);                                                            \
        const auto& tf_b = (b);                                                            \
        if (!(tf_a == tf_b)) {                                                             \
            std::ostringstream tf_os;                                                      \
            tf_os << #a " == " #b " (" << tf_a << " vs " << tf_b << ")";                   \
            ::tf::fail(__FILE__, __LINE__, tf_os.str());                                   \
        }                                                                                  \
    } while (0)

#define TEST_MAIN() \
    int main(int argc, char** argv) { return ::tf::run_all(argc, argv); }
