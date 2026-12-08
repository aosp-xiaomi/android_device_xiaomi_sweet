/*
 * SPDX-FileCopyrightText: 2026 The PixelOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>

/*
 * ArcSoft's NEON loops load one vector past the end of their buffers. Scudo
 * ends large allocations at a guard page, so that load faults. extract-files.py
 * points the blobs' malloc, calloc and realloc imports here.
 */
#define OVERREAD_SLACK 64

static bool add_slack(size_t size, size_t* padded) {
    if (__builtin_add_overflow(size, OVERREAD_SLACK, padded)) {
        errno = ENOMEM;
        return false;
    }
    return true;
}

void* Malloc(size_t size) {
    size_t padded;
    return add_slack(size, &padded) ? malloc(padded) : NULL;
}

void* Calloc(size_t count, size_t size) {
    size_t total, padded;
    if (__builtin_mul_overflow(count, size, &total)) {
        errno = ENOMEM;
        return NULL;
    }
    return add_slack(total, &padded) ? calloc(1, padded) : NULL;
}

void* Realloc(void* ptr, size_t size) {
    size_t padded;
    if (size == 0) {
        return realloc(ptr, 0);
    }
    return add_slack(size, &padded) ? realloc(ptr, padded) : NULL;
}
