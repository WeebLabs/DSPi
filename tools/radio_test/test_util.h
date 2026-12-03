/*
 * test_util.h: shared check counter for the radio host tests.
 */
#ifndef RADIO_TEST_UTIL_H
#define RADIO_TEST_UTIL_H

#include <stdio.h>

static int g_checks, g_fails;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        g_checks++;                                                   \
        if (!(cond)) {                                                \
            g_fails++;                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);               \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

static inline int test_summary(const char *name) {
    printf("%s: %d checks, %d failed: %s\n", name, g_checks, g_fails, g_fails ? "FAIL" : "PASS");
    return g_fails ? 1 : 0;
}

#endif // RADIO_TEST_UTIL_H
