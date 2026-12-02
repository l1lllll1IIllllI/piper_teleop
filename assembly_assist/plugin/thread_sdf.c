// 나사 형상의 SDF 플러그인 (MuJoCo 의 SDF 접촉용). 크기를 속성으로 준다 → 실제 부품 크기로 쓸 수 있다.
//   thread.sdf.male     수나사 끝 (원점 = 나사 끝 중심, +z = 몸통 쪽). 나사 구간 length, 끝 모따기 chamfer, 그 위에 원통 몸통
//   thread.sdf.female   암나사 구멍이 난 블록 (원점 = 구멍 입구 중심, 구멍은 -z 로). 입구 모따기 chamfer, 반지름 틈 clearance
// 나사산은 삼각파: 표면 반지름 = (radius - depth/2) + (depth/2) * tri(z / lead - hand * phi / 2pi)
// MuJoCo 공식 예제 (plugin/sdf 의 bolt, nut) 와 같은 방식 (삼각파 나사산 + 유한 차분 기울기) 이고 치수만 속성으로 뺐다.
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <mujoco/mujoco.h>
#include <mujoco/mjplugin.h>

#define NM 8
#define NF 9
static const char* const male_names[NM] = {"radius", "lead", "depth", "length", "chamfer", "body_radius", "body_length", "hand"};
static const double male_def[NM] = {0.019, 0.0049, 0.003, 0.016, 0.002, 0.019, 0.01, 1};
static const char* const female_names[NF] = {"radius", "lead", "depth", "clearance", "hole_depth", "chamfer", "half_width", "height", "hand"};
static const double female_def[NF] = {0.019, 0.0049, 0.003, 0.0003, 0.018, 0.002, 0.04, 0.025, 1};

static double tri(double u) { return 4 * fabs(u - floor(u) - 0.5) - 1; }
static double max2(double a, double b) { return a > b ? a : b; }
static double min2(double a, double b) { return a < b ? a : b; }

static mjtNum male_dist(const mjtNum p[3], const mjtNum* a) {
  double Ro = a[0], lead = a[1], A = a[2] / 2, Lt = a[3], ch = a[4], Rb = a[5], Lb = a[6], hand = a[7];
  double rho = sqrt(p[0] * p[0] + p[1] * p[1]), phi = atan2(p[1], p[0]), z = p[2], Rm = Ro - A;
  double k = 1 / sqrt(1 + (4 * A / lead) * (4 * A / lead));
  double dth = (rho - (Rm + A * tri(z / lead - hand * phi / (2 * mjPI)))) * k;
  double dcone = (rho - (Rm - A - ch + z)) * 0.7071067811865476;
  double part = max2(max2(dth, dcone), max2(-z, z - Lt));
  double body = max2(rho - Rb, max2(Lt - z, z - (Lt + Lb)));
  return min2(part, body);
}
static mjtNum female_dist(const mjtNum p[3], const mjtNum* a) {
  double Ro = a[0], lead = a[1], A = a[2] / 2, cl = a[3], D = a[4], ch = a[5], W = a[6], H = a[7], hand = a[8];
  double rho = sqrt(p[0] * p[0] + p[1] * p[1]), phi = atan2(p[1], p[0]), z = p[2], Rm = Ro - A + cl;
  double k = 1 / sqrt(1 + (4 * A / lead) * (4 * A / lead));
  double dh = (rho - (Rm + A * tri(z / lead - hand * phi / (2 * mjPI)))) * k;
  double removed = max2(dh, -D - z);
  double dc = (rho - (Ro + cl + ch + z)) * 0.7071067811865476;
  removed = min2(removed, dc);
  double block = max2(max2(fabs(p[0]) - W, fabs(p[1]) - W), max2(z, -H - z));
  return max2(block, -removed);
}
static void conv(mjtNum* out, const char* const* names, const double* def, int n, const char* value[]) {
  for (int i = 0; i < n; i++) { out[i] = def[i]; if (value && value[i] && value[i][0]) { char* e; double v = strtod(value[i], &e); if (e != value[i]) out[i] = v; } }
}
static void male_attr(mjtNum attribute[], const char* name[], const char* value[]) { (void)name; conv(attribute, male_names, male_def, NM, value); }
static void female_attr(mjtNum attribute[], const char* name[], const char* value[]) { (void)name; conv(attribute, female_names, female_def, NF, value); }
static void male_aabb(mjtNum aabb[6], const mjtNum* a) { double r = max2(a[0], a[5]), h = (a[3] + a[6]) / 2; aabb[0] = 0; aabb[1] = 0; aabb[2] = h; aabb[3] = r; aabb[4] = r; aabb[5] = h; }
static void female_aabb(mjtNum aabb[6], const mjtNum* a) { aabb[0] = 0; aabb[1] = 0; aabb[2] = -a[7] / 2; aabb[3] = a[6]; aabb[4] = a[6]; aabb[5] = a[7] / 2; }

static int init_any(const mjModel* m, mjData* d, int instance, const char* const* names, const double* def, int n) {
  mjtNum* a = (mjtNum*)malloc(sizeof(mjtNum) * n); if (!a) return -1;
  const char* v[NF];
  for (int i = 0; i < n; i++) v[i] = mj_getPluginConfig(m, instance, names[i]);
  conv(a, names, def, n, v); d->plugin_data[instance] = (uintptr_t)a; return 0;
}
static int male_init(const mjModel* m, mjData* d, int instance) { return init_any(m, d, instance, male_names, male_def, NM); }
static int female_init(const mjModel* m, mjData* d, int instance) { return init_any(m, d, instance, female_names, female_def, NF); }
static void any_destroy(mjData* d, int instance) { free((void*)d->plugin_data[instance]); d->plugin_data[instance] = 0; }
static int no_state(const mjModel* m, int instance) { (void)m; (void)instance; return 0; }
static void no_reset(const mjModel* m, mjtNum* s, void* data, int instance) { (void)m; (void)s; (void)data; (void)instance; }
static void no_compute(const mjModel* m, mjData* d, int instance, int cap) { (void)m; (void)d; (void)instance; (void)cap; }

static mjtNum male_d(const mjtNum p[3], const mjData* d, int instance) { return male_dist(p, (const mjtNum*)d->plugin_data[instance]); }
static mjtNum female_d(const mjtNum p[3], const mjData* d, int instance) { return female_dist(p, (const mjtNum*)d->plugin_data[instance]); }
#define GRAD(fn) \
  const mjtNum* a = (const mjtNum*)d->plugin_data[instance]; const double eps = 1e-7; mjtNum q[3] = {p[0], p[1], p[2]}; \
  for (int i = 0; i < 3; i++) { q[i] = p[i] + eps; double f1 = fn(q, a); q[i] = p[i] - eps; double f0 = fn(q, a); q[i] = p[i]; g[i] = (f1 - f0) / (2 * eps); }
static void male_g(mjtNum g[3], const mjtNum p[3], const mjData* d, int instance) { GRAD(male_dist) }
static void female_g(mjtNum g[3], const mjtNum p[3], const mjData* d, int instance) { GRAD(female_dist) }

mjPLUGIN_LIB_INIT(thread_sdf) {
  mjpPlugin pm; mjp_defaultPlugin(&pm);
  pm.name = "thread.sdf.male"; pm.capabilityflags |= mjPLUGIN_SDF; pm.nattribute = NM; pm.attributes = male_names; pm.nstate = no_state; pm.init = male_init; pm.destroy = any_destroy; pm.reset = no_reset; pm.compute = no_compute;
  pm.sdf_distance = male_d; pm.sdf_gradient = male_g; pm.sdf_staticdistance = male_dist; pm.sdf_attribute = male_attr; pm.sdf_aabb = male_aabb; mjp_registerPlugin(&pm);
  mjpPlugin pf; mjp_defaultPlugin(&pf);
  pf.name = "thread.sdf.female"; pf.capabilityflags |= mjPLUGIN_SDF; pf.nattribute = NF; pf.attributes = female_names; pf.nstate = no_state; pf.init = female_init; pf.destroy = any_destroy; pf.reset = no_reset; pf.compute = no_compute;
  pf.sdf_distance = female_d; pf.sdf_gradient = female_g; pf.sdf_staticdistance = female_dist; pf.sdf_attribute = female_attr; pf.sdf_aabb = female_aabb; mjp_registerPlugin(&pf);
}
