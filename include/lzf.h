#pragma once
#include <cstddef>

// Minimal LZF decompression
namespace lzf
{
  unsigned int decompress(const void* in_data, unsigned int in_len, void* out_data, unsigned int out_len);
}
