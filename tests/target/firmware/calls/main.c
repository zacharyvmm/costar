// Functions with one kind of argument and result each, that main() calls once:
// what calls.hpp reads as they start and return is compared with what is
// passed here.
#define ALONE __attribute__((noipa))

struct float_int { float f; int i; };
struct int_float { int i; float f; };
struct char_double { char c; double d; };
struct short_float { short s; float f; };
struct float_double { float f; double d; };
struct two_floats { float f[2]; };
struct wrapped { struct { float f; } inside; short s[1]; };
struct three { float f; int i, j; };
struct float_long { float f; long long l; };
struct long_only { long long ticks; };
struct small { signed char value; };
union either { float f; int i; };
enum colour { RED, GREEN, BLUE = 300 };

volatile int sink;
volatile double sink_double;
volatile struct { float f; double d; int i; unsigned char byte; long long l; struct small small; long long ticks; } got;

ALONE void take_float_int(struct float_int s, int next) { sink = s.i + next; }
ALONE void take_int_float(struct int_float s, int next) { sink = s.i + next; }
ALONE void take_char_double(struct char_double s, int next) { sink = s.c + next; }
ALONE void take_short_float(struct short_float s, int next) { sink = s.s + next; }
ALONE void take_float_double(struct float_double s, float next) { sink_double = s.d + next; }
ALONE void take_two_floats(struct two_floats s, int next) { sink = s.f[0] < s.f[1] ? next : 0; }
ALONE void take_wrapped(struct wrapped s, int next) { sink = s.s[0] + next; }
ALONE void take_three(struct three s, int next) { sink = s.j + next; }
ALONE void take_float_long(struct float_long s, int next) { sink = (int)s.l + next; }
ALONE void take_either(union either s, float f, int next) { sink = s.i + (f > 0) + next; }
ALONE void take_double_int(double d, int i, float f) { sink = (d > f) + i; }
// Neither register file has room for the last struct in full.
ALONE void take_many(int a, int b, int c, int d, int e, int f, int g, struct float_int s, struct int_float t) {
  sink = a + b + c + d + e + f + g + s.i + t.i;
}
ALONE void take_floats(float a, float b, float c, float d, float e, float f, float g, float h, struct float_int s, int next) {
  sink = (a + b + c + d + e + f + g + h > 0) + s.i + next;
}
ALONE void take_long_double(long double d, int next) { sink = (d != 0) + next; }

ALONE float make_float(int next) { return next == 0 ? 0 : 1.5f; }
ALONE double make_double(int next) { return next == 0 ? 0 : 2.25; }
ALONE int make_int(int next) { return next + 1; }
ALONE unsigned char make_byte(int next) { return (unsigned char)(next + 1); }
ALONE long long make_long(int next) { return (long long)next << 32 | 5; }
ALONE struct small make_small(int next) { return (struct small){(signed char)next}; }
ALONE struct long_only make_ticks(int next) { return (struct long_only){next}; }
ALONE struct float_int make_float_int(int next) { return (struct float_int){0.5f, next}; }
ALONE struct int_float make_int_float(int next) { return (struct int_float){next, 0.5f}; }
ALONE struct float_double make_float_double(int next) { return (struct float_double){0.5f, next == 0 ? 0 : 0.25}; }
ALONE struct three make_three(int next) { return (struct three){0.5f, next, 7}; }
ALONE long double make_long_double(int next) { return next == 0 ? 0 : 1; }
ALONE enum colour make_colour(int next) { return next == 0 ? RED : BLUE; }
ALONE void make_nothing(int next) { sink = next; }
ALONE void done(void) { sink = 0; }

int main(void) {
  take_float_int((struct float_int){1.5f, 7}, 8);
  take_int_float((struct int_float){7, 1.5f}, 8);
  take_char_double((struct char_double){'x', 2.5}, 8);
  take_short_float((struct short_float){-2, 1.5f}, 8);
  take_float_double((struct float_double){1.5f, 2.5}, 3.5f);
  take_two_floats((struct two_floats){{1.5f, 2.5f}}, 8);
  take_wrapped((struct wrapped){{1.5f}, {7}}, 8);
  take_three((struct three){1.5f, 6, 7}, 8);
  take_float_long((struct float_long){1.5f, 7}, 8);
  take_either((union either){1.5f}, 2.5f, 8);
  take_double_int(2.5, 7, 1.5f);
  take_many(1, 2, 3, 4, 5, 6, 7, (struct float_int){1.5f, 8}, (struct int_float){9, 2.5f});
  take_floats(1, 2, 3, 4, 5, 6, 7, 8, (struct float_int){1.5f, 7}, 9);
  take_long_double(1, 8);

  got.f = make_float(1);
  got.d = make_double(1);
  got.i = make_int(1);
  got.byte = make_byte(1);
  got.l = make_long(1);
  got.small.value = make_small(1).value;
  got.ticks = make_ticks(1).ticks;
  sink = make_float_int(3).i;
  sink = make_int_float(3).i;
  sink_double = make_float_double(3).d;
  sink = make_three(3).i;
  sink = make_long_double(3) != 0;
  sink = make_colour(3);
  make_nothing(3);
  done();
  for (;;) {
  }
}
