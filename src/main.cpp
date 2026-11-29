/*
Small piece of code for fun.

Basically you define a measure function/metric in `measure`, and this code tries
to fold a 2d plane into the right shape to respect this metric.
Many examples are already available in this `measure` function.
Note that initially this code was folding a 1d curve so some of these examples
don't include a y coordinate, which will result in the plane folding into a
line. Also the measure function must have a stricly positive output value in
order to increase likeliness of convergence. Beware that nan and inf values
could appear. Minimal measures (ahah) were taken to limit the effect of those
situations.

To this kind of problem there are many answers, and this code randomly converges
towards one. The validity of this code is not proven. There might be instances
where it just doesn't converge for a metric that does defined a valid 2d manifold
that can be viewed in 3d space.

There's are two speed parameters that you can tweak:
1. DAMP_M : The speed factor of each computation. The greater the more imprecise.
            Which is why I've made it so that with time it get's smaller and
            smaller.
2. The number of simulation step per frame. On my computer with -O3 it runs at
   700fps so I could increase it to get efficiency. See far below, the given
   value is W*H.

Each step of the simulation the "adapter" selects two points and computes their
expected distance (using the given metric), and their actual distance, and
pushes both points a bit towards where they should be. This is a O(n^2) algorithm
and there's probably better, but I just wrote this off the top of my head and
didn't really spend much time bothering with optimization or correctness.
   
To compile and run (if you have amake):
./amake sb run

Or just compile this file (use -O3 for faster convergence) and link it with:
`-lraylib -lGL -lX11` (or if you have the wayland version of raylib -lwayland
I think).
*/

#include <cmath>
#include <raylib.h>
#include <raymath.h>
#include <print>
#include <sys/types.h>

/*
  x: in [0,1)
  r: in [0,1]
*/
float measure(float x, float y)
{
  const float u = std::sqrt(x*x + y*y); // euclidian measure
  // return 4 * x*x - 4 * x + 1;
  // return u;
  // return std::sin(x*x*PI);
  // return std::sin(x*PI) * std::sin(y*PI*4.f) * 16.f;
  // return std::sin(u*PI*1.1);
  const float sx = std::sin(x*PI*1.1f);
  const float sy = std::sin(y*PI*1.1f);
  return std::sqrt(sx*sx+sy*sy);
  // return std::min(std::sin(x*PI*1.1), std::sin(y*PI*1.1));
  // return std::sin(x*y*PI);
  // return std::abs(x);
  // cylinder (supposedly, but apparently not)
  // const float sx = std::sin(x*PI);
  // return std::sqrt( sx*sx + y*y);
}

float idist(int ax, int ay, int bx, int by)
{
  return std::sqrt(float(ax-bx)*(ax-bx) + (ay-by)*(ay-by));
}

static constexpr int W = 64, H = 64;
Vector3 pts[W*H];
Vector3 rpts[W*H];

template <auto F>
bool v3(Vector3 v)
{
  return F(v.x) or F(v.y) or F(v.z);
}

bool isnan_v3(Vector3 v)
{ return v3<[](float x){ return std::isnan(x); }>(v); }

void adapt_pass(float DAMP_M)
{
  // Damping measure adapt effect.
  // 1 means chosen points will snap to their expected position
  // 0 means chosen points won't move
  static constexpr float DAMP_P = 0.1f;

  const int ax = GetRandomValue(0, W-1);
  const int ay = GetRandomValue(0, H-1);
  int bx = GetRandomValue(0, W-2);
  int by = GetRandomValue(0, H-2);
  if (bx >= ax)
    bx++;
  if (by >= ay)
    by++;
  const float AX = ax/float(W-1),
              BX = bx/float(W-1);
  const float AY = ay/float(H-1),
              BY = by/float(H-1);
  const float dist = measure(std::abs(AX - BX), std::abs(AY - BY));
  const Vector3 vi_dir = pts[ax+ay*W] - pts[bx+by*W];
  const float vi_dist = Vector3Length(vi_dir);
  if (vi_dist > 0.01f)
  {
    const Vector3 expected_dir = vi_dir / vi_dist * dist;
    const Vector3 offset = vi_dir - expected_dir;
    pts[ax + ay*W] -= (offset / 2) * DAMP_M;
    pts[by + by*W] += (offset / 2) * DAMP_M;
  }
  if (isnan_v3(pts[ax + ay*W]))
    pts[ax + ay*W] = {0, 0, 0};
  if (isnan_v3(pts[bx + by*W]))
    pts[bx + by*W] = {0, 0, 0};
  // A small algo to give it a bit of volume but useless in 2D.
  // for (ssize_t y = 0; y < H; ++y)
  // {
  //   for (ssize_t x = 0; x < W; ++x)
  //   {
  //     if ((x == ax and y == ay) or (x == bx and y == by))
  //       continue;
  //     const float a_influence = idist(ax, ay, x, y);
  //     const float b_influence = idist(bx, by, x, y);
  //     const auto a2i = pts[x+y*W] - pts[ax+ay*W];
  //     const auto b2i = pts[x+y*W] - pts[ax+ay*W];
    
  //     if (Vector3Length(a2i) < 1.f/std::max(W, H))
  //       pts[x+y*W] += a2i * a_influence * DAMP_P;
  //     if (Vector3Length(b2i) < 1.f/std::max(W, H))
  //       pts[x+y*W] += b2i * b_influence * DAMP_P;
  //   }
  // }
}

// Smoother coz otherwise it doesn't look nice
void pts2rpts()
{
  for (ssize_t y = 0; y < H-1; ++y)
  {
    for (ssize_t x = 0; x < W-1; ++x)
    {
      const auto target = (
        pts[x+y*W]
      + pts[x+1+y*W]
      + pts[x+(y+1)*W]
      + pts[x+1+(y+1)*W]
      ) / 4.f;
      rpts[x+y*W] = Vector3Lerp(rpts[x+y*W], target, 0.1f);
    }
  }
  // Further smoothing
  for (ssize_t y = 0; y < H-1; ++y)
  {
    for (ssize_t x = 0; x < W-1; ++x)
    {
      const auto target = (
        rpts[x+y*W]
      + rpts[x+1+y*W]
      + rpts[x+(y+1)*W]
      + rpts[x+1+(y+1)*W]
      ) / 4.f;
      rpts[x+y*W] = target;
    }
  }
}

// It'd be much better to run this on the gpu but whatever, not like I have
// the time and energy to bother with shaders and what not.
int main()
{
  InitWindow(1600, 900, "MeasureBend");
  SetRandomSeed(time(nullptr));
  // SetTargetFPS(60);
  Camera3D camera;
  camera.target = {0, 0, 0};
  camera.fovy = 40.f;
  camera.position = {0, 10, 5};
  camera.projection = CAMERA_PERSPECTIVE;
  camera.up = {0, 1, 0};

  for (ssize_t y = 0; y < H; ++y)
  {
    for (ssize_t x = 0; x < W; ++x)
    {
      pts[x+y*W] = { (x - int(W/2))/float(W), 0, (y - int(H/2))/float(H) };
      // vvv This is very important otherwise all solutions that involve
      //     the third dimension are ignored/innaccessible.
      pts[x+y*W].y += GetRandomValue(-100, 100)/10000.f;
      rpts[x+y*W] = pts[x+y*W];
    }
  }

  HideCursor();
  while (not WindowShouldClose())
  {
    UpdateCamera(&camera, CAMERA_FREE);
    SetMousePosition(GetScreenWidth()/2, GetScreenHeight()/2);
    BeginDrawing();
    ClearBackground(BLACK);
    BeginMode3D(camera);
    DrawGrid(16, 1);
    const Vector3 cam_dir = Vector3Normalize(camera.target - camera.position);
    for (ssize_t y = 0; y < H-2; ++y)
    {
      for (ssize_t x = 0; x < W-2; ++x)
      {
        const auto A = rpts[x+y*W];
        const auto B = rpts[x+1+y*W];
        const auto C = rpts[x+(y+1)*W];
        const auto D = rpts[x+1+(y+1)*W];
        const Vector3 normal = Vector3CrossProduct(
          Vector3Normalize(B - A), Vector3Normalize(C - A)
        );
        const float align = Vector3DotProduct(normal, cam_dir) * 0.9f;
        // const float color_correct = align * 2 - 1;
        const Color CL = {
          (uint8_t)(x*255/W),
          (uint8_t)(y*255/H),
          127,
          255
        };
        DrawTriangle3D(
          A, C, B,
          ColorBrightness(CL, align)
        );
        DrawTriangle3D(
          D, B, C,
          ColorBrightness(CL, align)
        );
        DrawTriangle3D(
          A, B, C,
          ColorBrightness(CL, -align)
        );
        DrawTriangle3D(
          D, C, B,
          ColorBrightness(CL, -align)
        );
      }
    }
    EndMode3D();
    const float DAMP_M = 0.03f/std::pow(GetTime()+1.f, 0.5f);
    DrawFPS(0, 0);
    DrawText(TextFormat("DAMP_M: %f", DAMP_M), 0, 30, 30, WHITE);
    EndDrawing();
    for (size_t i = 0; i < W*H; ++i)
      adapt_pass(DAMP_M);
    pts2rpts();
  }
}
// eepy time !

