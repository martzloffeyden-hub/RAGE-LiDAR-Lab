#include <stdint.h>

enum { ASYNC = 101, SYNC = 102, READ = 103 };
static uint64_t operation, args[9], result;
static int argc_seen, next, async_hit_polls, invalid_calls, starts, synchronous;

void stub_reset(void)
{
    next = async_hit_polls = invalid_calls = starts = synchronous = 0;
}

int stub_invalid_calls(void) { return invalid_calls; }
int stub_starts(void) { return starts; }

void stub_begin(uint64_t hash)
{
    operation = hash;
    argc_seen = 0;
}

void stub_push(uint64_t value)
{
    if (argc_seen < 9) {
        args[argc_seen++] = value;
    } else {
        ++invalid_calls;
    }
}

static int ray_matches(void)
{
    const float coordinates[] = {1.0f, -2.5f, 3.25f, 7.0f, -8.0f, 9.5f};
    for (int i = 0; i < 6; ++i) {
        union { float f; uint32_t bits; } input = {coordinates[i]};
        if (args[i] != input.bits) {
            return 0;
        }
    }
    return args[6] == 219 && (int64_t)args[7] == -4 && args[8] == 7;
}

struct NativeVector { float x; uint32_t a; float y; uint32_t b; float z; uint32_t c; };
_Static_assert(sizeof(struct NativeVector) == 24, "ScriptHook vector wire size");

uint64_t *stub_call(void)
{
    result = 0;
    if ((operation == ASYNC || operation == SYNC) && argc_seen == 9 && ray_matches()) {
        ++starts;
        synchronous = operation == SYNC;
        result = next < 2 ? (uint64_t)(41 + next) : 0;
        ++next;
    } else if (operation == READ && argc_seen == 6) {
        if (args[0] == 41) {
            if (!synchronous && async_hit_polls++ == 0) {
                result = 1;
                return &result;
            }
            *(uint64_t *)(uintptr_t)args[1] = 1;
            *(struct NativeVector *)(uintptr_t)args[2] = (struct NativeVector){4.0f, 0, -6.0f, 0, 7.5f, 0};
            *(struct NativeVector *)(uintptr_t)args[3] = (struct NativeVector){0.0f, 0, -1.0f, 0, 0.0f, 0};
            *(uint64_t *)(uintptr_t)args[4] = UINT64_C(0xf0abad01);
            *(uint64_t *)(uintptr_t)args[5] = 12345;
            result = 2;
        } else if (args[0] == 42) {
            result = 2;
        }
    } else {
        ++invalid_calls;
    }
    return &result;
}
