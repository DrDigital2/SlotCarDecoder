#include <stddef.h>
#include <string.h>

void *memset(void *dst, int value, size_t count)
{
    unsigned char *p = (unsigned char *)dst;
    const unsigned char v = (unsigned char)value;

    while (count-- > 0U) {
        *p++ = v;
    }

    return dst;
}

void *memcpy(void *dst, const void *src, size_t count)
{
    unsigned char *d = (unsigned char *)dst;
    const unsigned char *s = (const unsigned char *)src;

    while (count-- > 0U) {
        *d++ = *s++;
    }

    return dst;
}

void *memmove(void *dst, const void *src, size_t count)
{
    unsigned char *d = (unsigned char *)dst;
    const unsigned char *s = (const unsigned char *)src;

    if (d == s) {
        return dst;
    }

    if (d < s) {
        while (count-- > 0U) {
            *d++ = *s++;
        }
    } else {
        d += count;
        s += count;
        while (count-- > 0U) {
            *--d = *--s;
        }
    }

    return dst;
}
