#pragma once
#include <cstdio>
inline int g_failures = 0;
#define CHECK(cond) do { \
  if (!(cond)) { \
    std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    ++g_failures; \
  } \
} while (0)
