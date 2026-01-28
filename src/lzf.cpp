#include "lzf.h"
#include <cstring>
#include <iostream>

namespace lzf
{

  // Adapted from LibLZF (BSD/GPL)
  unsigned int decompress(const void* in_data, unsigned int in_len, void* out_data, unsigned int out_len)
  {
    const unsigned char*       ip      = (const unsigned char*)in_data;
    unsigned char*             op      = (unsigned char*)out_data;
    const unsigned char* const in_end  = ip + in_len;
    unsigned char* const       out_end = op + out_len;

    do
    {
      unsigned int ctrl = *ip++;

      if (ctrl < (1 << 5))
      { // Literal run
        ctrl++;

        if (op + ctrl > out_end || ip + ctrl > in_end)
        {
          return 0;
        }

        // Copy literals
        memcpy(op, ip, ctrl);
        ip += ctrl;
        op += ctrl;
      }
      else
      { // Back reference
        unsigned int len = ctrl >> 5;

        // Ref is pointer arithmetic: op - offset
        unsigned char* ref = op - ((ctrl & 0x1f) << 8) - 1;

        if (len == 7)
        {
          len += *ip++; // Long length
        }

        ref -= *ip++;

        if (op + len + 2 > out_end)
        {
          return 0;
        }

        if (ref < (unsigned char*)out_data)
        { // Underflow
          return 0;
        }

        *op++ = *ref++;
        *op++ = *ref++;
        do
        {
          *op++ = *ref++;
        } while (--len);
      }
    } while (ip < in_end);

    return (unsigned int)(op - (unsigned char*)out_data);
  }

} // namespace lzf
