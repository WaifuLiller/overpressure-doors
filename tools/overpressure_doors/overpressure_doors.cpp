/*
 * OVERPRESSURE Doors: a strong breaching charge blows the door off its hinges as a rigid body (0.4.0: by the charge's
 * force, a weak one pushes it open, a stronger one knocks it out of its frame, breaks it or vaporizes it).
 *
 * How the game does it (Door_Server::TakeDamage): DAMAGE_EXPLOSIVE that doesn't destroy the door (damage < health) calls
 * Door_Server::Open(..., BY_TOOL) and spawns a few broken pieces: the door swings open on its hinges, on the server,
 * and the client door follows by interpolating towards the transforms the server sends (Entity_Client source/target).
 * More damage than its health shatters the door instead (frag grenades, big blasts): that is left to the game.
 *
 * Here, when that happens and the damage came from an explosive charge, the client's copy of the door is taken over:
 * a box (its model bounds) launched away from the side the charge was set from, spinning, under gravity, in 4 ms
 * substeps of the client's own dt (so the slow-motion mod slows it too). Its eight corners collide with the floor and
 * with walls and objects (COL_SOLID rays from where each corner was to where it is, ignoring the door itself), with a
 * little bounce and a lot of friction, until it lies still. Each client update then puts the pose back after the game's
 * interpolation (the overpressure_drag way).
 *
 * Visual only: the server's door still swings open as vanilla, so its collision (what blocks people and sight) stays
 * where a swung door would be. Replays play each thrown door's recorded flight back (0.2.4, "thrown doors in replays").
 */
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <wchar.h>
#include "../dk2ml_sdk/dk2ml.h"
#include "../shared/opfx_log.h"   /* LOGV: the detailed log */
#include "../shared/opfx_claim.h"
#include "../shared/opfx_doorhand.h"
#include "../shared/opfx_doorhalf.h"   /* 0.5.0: doors broken in half, drawn by the engine's door damage */   /* 2026-12-13: the hand on doors is OVERPRESSURE Misc's */

DK2ML_PLUGIN_MANIFEST(DK2ML_API_VERSION, "OVERPRESSURE Doors", "0.6.5", "Liller", "", 115);   /* last: the game version it was made for */

static const DK2ML_API* api;

/* ---------------- settings ---------------- */
static bool g_on = true;
static bool g_allThrow = false;   /* 0.5.3: the user's choice: every charge blows the door off its hinges (the old way); off by default */
static float g_force = 1.0f, g_bounce = 0.2f;

/* ---------------- game layout ---------------- */
static int32_t o_id = -1, o_origin = -1, o_left = -1, o_up = -1, o_fwd = -1, o_scale = -1, o_min = -1, o_max = -1, o_health = -1;
static int32_t o_gcCol = -1, o_srcOrigin = -1, o_dstOrigin = -1, o_srcRot = -1, o_dstRot = -1, o_moved = -1;
static int32_t o_dmgAmount = -1, o_dmgType = -1, o_dmgWeapon = -1, o_dmgOwner = -1, o_dmgFrom = -1, o_dmgHit = -1, o_eqType = -1;
static int32_t o_rpOrigin = -1, o_rpDir = -1, o_rpDist = -1, o_rpFlags = -1, o_rpIgnore = -1, o_rrDist = -1, o_rrNormal = -1, o_rrOverlap = -1;
static uint32_t sz_rp, sz_rr, g_solid;
static int64_t g_dmgExplosive = 2, g_eqCharge = 5;
static void** g_gameClient;
typedef bool (*RaycastFn)(const void* world, const void* params, void* result);
typedef void (*QuatToM3Fn)(const float* quat, float* m3);
typedef void (*SetTransformRawFn)(void* self, const float* origin, const float* m3, float scale);
static RaycastFn g_raycast; static QuatToM3Fn g_quatToM3; static SetTransformRawFn g_setTransformRaw;

template <class T> static T& F(void* base, int32_t off) { return *(T*)((unsigned char*)base + off); }
typedef void (*EntityFn)(void* self);
/* The game runs FieldOfView_Server::Update (line-of-sight raycasts) on its own thread between server updates; a
 * collision shape moved meanwhile can corrupt the physics scene it reads (overpressure_brass / overpressure_drag found this out). Every
 * server door move here holds this lock, which that thread holds while it works. */
#include "../shared/opfx_fovlock.h"   /* one lock for every OVERPRESSURE plugin: see there */
#include "../shared/opfx_phys.h"     /* 0.1.46: the shared physics world (doors publish their boxes, ragdoll limbs come back) */
static int fov_lock_pre(DK2ML_Regs* r, void* u) { (void)r; (void)u; opfx_fov_acquire(); return DK2ML_CALL_ORIGINAL; }
static void fov_lock_post(DK2ML_Regs* r, void* u) { (void)r; (void)u; opfx_fov_release(); }

/* 2026-12-08: ray tests take the shared line-of-sight lock too. PhysX applies the scene's pending shape moves to its
 * query tree on the first query after them, so a ray cast here while the game's FOV thread casts its own rewrote the
 * tree under that thread: crashes in IncrementalAABBTree::remove / updateFast and IncrementalAABBPrunerCore::updateMapping
 * (00:53, 04:17, 04:59, 20:16). Every ray goes through this; the lock is re-entrant on the thread that holds it. */
static RaycastFn g_raycastRaw;
static bool locked_raycast(const void* w, const void* p, void* r) { opfx_fov_acquire(); bool ok = g_raycastRaw(w, p, r); opfx_fov_release(); return ok; }

/* ---------------- small vector maths ---------------- */
struct V3 { float x, y, z; };
static V3 v3(float x, float y, float z) { V3 r = { x, y, z }; return r; }
static V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V3 cross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static float len(V3 a) { return sqrtf(dot(a, a)); }
static V3 norm(V3 a, V3 fb) { float l = len(a); return l > 1e-6f ? a * (1.0f / l) : fb; }
static uint32_t g_rng = 0x6C8E9CF5u;   /* 0.5.5: mixed with the clock at start (it was the same rolls every launch) */
static float frand(void) { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) * (1.0f / 16777216.0f); }
static float frange(float a, float b) { return a + (b - a) * frand(); }

/* quaternion (x, y, z, w), rotating local into world; R's columns are where local x, y, z go */
struct Q { float x, y, z, w; };
static void q_to_r(Q q, V3 R[3])
{
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z, xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z, wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    R[0] = v3(1 - 2 * (yy + zz), 2 * (xy + wz), 2 * (xz - wy));
    R[1] = v3(2 * (xy - wz), 1 - 2 * (xx + zz), 2 * (yz + wx));
    R[2] = v3(2 * (xz + wy), 2 * (yz - wx), 1 - 2 * (xx + yy));
}
static Q r_to_q(V3 X, V3 Y, V3 Z)
{
    float m00 = X.x, m10 = X.y, m20 = X.z, m01 = Y.x, m11 = Y.y, m21 = Y.z, m02 = Z.x, m12 = Z.y, m22 = Z.z; Q q;
    float tr = m00 + m11 + m22;
    if (tr > 0) { float s = sqrtf(tr + 1.0f) * 2; q.w = 0.25f * s; q.x = (m21 - m12) / s; q.y = (m02 - m20) / s; q.z = (m10 - m01) / s; }
    else if (m00 > m11 && m00 > m22) { float s = sqrtf(1.0f + m00 - m11 - m22) * 2; q.w = (m21 - m12) / s; q.x = 0.25f * s; q.y = (m01 + m10) / s; q.z = (m02 + m20) / s; }
    else if (m11 > m22) { float s = sqrtf(1.0f + m11 - m00 - m22) * 2; q.w = (m02 - m20) / s; q.x = (m01 + m10) / s; q.y = 0.25f * s; q.z = (m12 + m21) / s; }
    else { float s = sqrtf(1.0f + m22 - m00 - m11) * 2; q.w = (m10 - m01) / s; q.x = (m02 + m20) / s; q.y = (m12 + m21) / s; q.z = 0.25f * s; }
    return q;
}
static V3 rot(const V3 R[3], V3 l) { return R[0] * l.x + R[1] * l.y + R[2] * l.z; }
static V3 unrot(const V3 R[3], V3 w) { return v3(dot(R[0], w), dot(R[1], w), dot(R[2], w)); }

/* ---------------- the collision world ---------------- */
static const void* world(void)
{
    void* gc = g_gameClient ? *g_gameClient : NULL;
    return gc ? F<const void*>(gc, o_gcCol) : NULL;
}
static bool ray(const void* w, V3 from, V3 dir, float dist, uint32_t ignore, float* t, V3* n)
{
    alignas(16) unsigned char prm[256], res[256];
    memset(prm, 0, sz_rp); memset(res, 0, sz_rr);
    F<V3>(prm, o_rpOrigin) = from; F<V3>(prm, o_rpDir) = dir; F<float>(prm, o_rpDist) = dist;
    F<uint32_t>(prm, o_rpFlags) = g_solid; F<uint32_t>(prm, o_rpIgnore) = ignore;
    if (!g_raycast(w, prm, res)) return false;
    if (o_rrOverlap >= 0 && F<bool>(res, o_rrOverlap)) return false;   /* started inside something: no hit */
    *t = F<float>(res, o_rrDist); *n = F<V3>(res, o_rrNormal);
    return *t >= 0 && *t <= dist;
}

/* ---------------- breaches waiting for the client (server -> client, same frame) ---------------- */
struct Want { uint32_t id; float ang; DWORD tick; float frac; };   /* 0.4.0 frac: a share of the full swing (a weak charge) */
static Want g_want[16];
/* 0.5.7 (the user: "disable the opening function for doors that are blown in half, they should be a failed breech and
 * require kicking or more, also make the door swing about 10% on a failed breach, but make it immovable"): the charge
 * swings it 10 % of the way (Door_Server::Open's own swing, cut like a weak charge's), then it is shut again where it
 * stands (DOOR_STATE_CLOSED at that angle), so the game offers a kick and nothing walks through. No loose-door physics:
 * pushes and shots don't move it. Opening by hand is refused (an Open order ends at once, a trooper's own door command
 * waits); a kick, a tool or another charge opens it, and from then on it is an ordinary (broken) door.
 * 0.5.0 (the user: "literally break the door in half, but it obstructs entry until the door is kicked open. The door
 * would let LoS through"): a door a charge broke in half stays shut on its hinges with its top half blown out: the
 * engine's door damage cuts it away above cut (0 its foot, 1 its top). Nothing walks through it, but it blocks no sight
 * (its collision loses COL_VISION_BLOCK), and any Open of it is a kick. Kept for the mission. */
struct Half { uint32_t id; float cut, seed; bool failed, settled; };   /* 0.5.7 failed: a failed breach, jammed ajar (settled: swung there, shut again) */
static Half g_half[16]; static void* g_halfNow;   /* g_halfNow: the door being broken, inside its TakeDamage */
static Half* half_find(uint32_t id) { if (!id) return NULL; for (auto& h : g_half) if (h.id == id) return &h; return NULL; }
struct Pending { uint32_t id; V3 away; DWORD tick; float f; };   /* f: 0.1.17, how hard (1 a charge, less: shot off its hinges) */
static Pending g_pend[16];
/* 0.2.5: how hard a charge throws the door: its physicsDetonationForce (the user, 2026-12-13). An Equipment_Template is a
 * ModifiableParamsList (its base, at 0), so the game's own lookup reads it. The square root of force / 200 (the
 * Breaching Charge, which throws as before): Slap Charge 25 -> 0.45 (the floor), NWS Door Charge 80 -> 0.63, Demo Charges
 * 150 -> 0.87. A charge without the value (another mod's) throws like a Breaching Charge. */
/* 0.6.3: the game's GetInt is folded into its callers since game version 115: the list is read here the way
 * ExplosiveCharge_Server::Detonate reads it (a List of { name[32], its FNV-1a hash, float }, matched by the hash) */
static int32_t o_mpList = -1, o_mpVal = -1; static uint32_t sz_mp;
static int params_get_int(const unsigned char* list, const char* name, int def)
{
    if (!list || o_mpList < 0) return def;
    const unsigned char* data = *(const unsigned char* const*)(list + o_mpList + 8); int n = *(const int32_t*)(list + o_mpList + 16);
    if (!data || n <= 0 || n > 1024) return def;
    uint32_t h = 0x811C9DC5u; for (const char* c = name; *c; c++) { h ^= (unsigned char)*c; h *= 0x01000193u; }
    for (int i = 0; i < n; i++, data += sz_mp) if (*(const uint32_t*)(data + 32) == h) return (int)*(const float*)(data + o_mpVal);
    return def;
}
static int charge_force(const unsigned char* wpn)   /* 0.4.0: -1 when the charge has no value (another mod's) */
{
    if (!wpn || o_mpList < 0) return -1;
    return params_get_int(wpn, "physicsDetonationForce", -1);
}
static float charge_force_k(const unsigned char* wpn)
{
    if (!wpn || o_mpList < 0) return 1.0f;
    int force = params_get_int(wpn, "physicsDetonationForce", 200);
    float k = force > 0 ? sqrtf((float)force / 200.0f) : 1.0f;
    k = k < 0.45f ? 0.45f : k > 1.4f ? 1.4f : k;
    static int logs; if (logs++ < 6) LOGV("charge physicsDetonationForce %d: the door is thrown at %.2f of a Breaching Charge's push", force, k);
    return k;
}

/* ---------------- flying doors ---------------- */
struct Door {
    void* e; uint32_t id; bool asleep;
    float scale;
    V3 cl;              /* centre of the box in the model's frame (scaled) */
    V3 he;              /* half extents */
    V3 invI;            /* inverse inertia about the centre, in the model's frame (mass 1) */
    V3 x, v, w; Q q;    /* centre, velocity, angular velocity (world), orientation */
    float floorY0, floorY, still;
    V3 corner[8];       /* last world positions of the corners */
    int thin;           /* the local axis through its face */
    uint32_t hitIds[8]; int nHit;   /* 0.1.13: people it has already struck (once each) */
    float tipSign, tipT;   /* 0.1.2: which way a door left on its edge falls, and how long it has been pushed */
    /* 0.1.14: leaving the frame: until it is clear of the wall (or 0.4 s) it flies straight out, with no wall contacts
     * and its spin held back, so it can't catch a jamb and twist in the doorway */
    bool clearing; V3 x0, out, wLater; float clearT, clearDist;
    float age, slowT;   /* 0.1.15: seconds since the blast, seconds spent slow on the floor */
};
#define ND 16
static Door g_d[ND];
static const float SUB = 0.004f, G = 9.81f, MU = 0.55f;

static void corners(const Door* d, const V3 R[3], V3 out[8])
{
    for (int i = 0; i < 8; i++) {
        V3 l = v3(i & 1 ? d->he.x : -d->he.x, i & 2 ? d->he.y : -d->he.y, i & 4 ? d->he.z : -d->he.z);
        out[i] = d->x + rot(R, l);
    }
}
static V3 inv_inertia_world(const Door* d, const V3 R[3], V3 a)
{
    V3 l = unrot(R, a); l = v3(l.x * d->invI.x, l.y * d->invI.y, l.z * d->invI.z);
    return rot(R, l);
}

static Door* door_find(void* e, uint32_t id) { for (auto& d : g_d) if (d.e == e && d.id == id) return &d; return NULL; }

/* the door's box in its model frame (scaled): centre and half extents. 0.1.2: a door's bounds are 10 m tall (the
 * game's collision height for walls and doors), which made the thrown door a 10 m plank that stayed on its edge: any
 * side over 3 m is taken as a 2.05 m door standing on the bounds' bottom. */
static void door_box(void* e, float s, V3* cl, V3* he)
{
    V3 mn = F<V3>(e, o_min) * s, mx = F<V3>(e, o_max) * s;
    float lo[3] = { mn.x < mx.x ? mn.x : mx.x, mn.y < mx.y ? mn.y : mx.y, mn.z < mx.z ? mn.z : mx.z };
    float ex[3] = { fabsf(mx.x - mn.x), fabsf(mx.y - mn.y), fabsf(mx.z - mn.z) };
    float c[3], h[3];
    for (int i = 0; i < 3; i++) {
        /* 0.5.6: 2.0 m times the door's scale (door_wood.khm is 0.878 x 2.0 m, drawn 1.00 m wide: 2.28 m tall); the
         * fixed 2.05 m left a broken door's top edge standing (the user: "The door's own top and side edge") */
        if (ex[i] > 3.0f) { if (lo[i] < 0 && lo[i] + ex[i] > 0) lo[i] = 0; ex[i] = 2.0f * (s > 0.3f && s < 3.0f ? s : 1.0f); }   /* from the model's floor */
        if (ex[i] < 0.04f) ex[i] = 0.04f;
        h[i] = ex[i] * 0.5f; c[i] = lo[i] + h[i];
    }
    *cl = v3(c[0], c[1], c[2]); *he = v3(h[0], h[1], h[2]);
}

/* take the client door over: its pose now, a push away from the charge */
static void door_start(void* e, uint32_t id, V3 away, float fk)
{
    Door* d = NULL;
    for (auto& x : g_d) if (!x.e) { d = &x; break; }
    if (!d) { d = &g_d[0]; for (auto& x : g_d) if (x.asleep) { d = &x; break; } }
    memset(d, 0, sizeof *d); d->e = e; d->id = id;
    V3 L = norm(F<V3>(e, o_left), v3(1, 0, 0)), U = norm(F<V3>(e, o_up), v3(0, 1, 0)), Fw = norm(F<V3>(e, o_fwd), v3(0, 0, 1));
    if (dot(cross(L, U), Fw) < 0) { api->Log("door %u: left/up/forward are left-handed: left alone", id); d->e = NULL; return; }
    d->q = r_to_q(L, U, Fw);
    float s = F<float>(e, o_scale); if (!(s > 0.05f && s < 20.0f)) s = 1.0f; d->scale = s;
    door_box(e, s, &d->cl, &d->he);
    V3 sz = d->he * 2.0f;   /* solid box, mass 1 */
    d->invI = v3(12.0f / (sz.y * sz.y + sz.z * sz.z), 12.0f / (sz.x * sz.x + sz.z * sz.z), 12.0f / (sz.x * sz.x + sz.y * sz.y));
    V3 R[3]; q_to_r(d->q, R);
    d->x = F<V3>(e, o_origin) + rot(R, d->cl);
    corners(d, R, d->corner);
    float lo = 1e9f; for (auto& c : d->corner) if (c.y < lo) lo = c.y;
    d->floorY0 = d->floorY = lo;
    /* the push: along its thinnest side, the way away from the charge points, plus a lift and a spin */
    int k = d->he.x <= d->he.y && d->he.x <= d->he.z ? 0 : d->he.z <= d->he.y ? 2 : 1;
    V3 nrm = R[k]; if (dot(nrm, away) < 0) nrm = nrm * -1.0f;
    d->thin = k; d->tipSign = frand() < 0.5f ? -1.0f : 1.0f;
    float f = g_force * fk;
    d->v = nrm * (frange(6.0f, 9.0f) * f) + v3(0, frange(1.0f, 2.2f) * f, 0) + v3(frange(-0.5f, 0.5f), 0, frange(-0.5f, 0.5f));
    /* the hinge side tears off last: spin about the vertical one way or the other, a tumble about the door's width,
     * and a little noise */
    V3 width = R[k == 0 ? 2 : 0]; if (k == 1) width = R[2];
    d->wLater = U * (frange(-4.0f, 4.0f) * f) + width * (frange(-3.5f, 3.5f) * f) + v3(frange(-1, 1), frange(-1, 1), frange(-1, 1));
    /* 0.1.14: out of the frame first: straight along its face normal (the sideways noise too could drag a corner
     * into a jamb), then the spin. Clear = moved its own half thickness, half a wall and a margin past where it hung. */
    { V3 nh = norm(v3(nrm.x, 0, nrm.z), nrm); d->v = nh * dot(d->v, nh) + v3(0, d->v.y, 0); }
    d->w = v3(0, 0, 0); d->clearing = true; d->x0 = d->x; d->out = nrm; d->clearT = 0;
    d->clearDist = (k == 0 ? d->he.x : k == 1 ? d->he.y : d->he.z) + 0.35f;
    static int logs; if (logs++ < 6)
        LOGV("door %u blown off: %.2f x %.2f x %.2f m (scale %.2f), thin axis %d, launched %.1f m/s", id, sz.x, sz.y, sz.z, s, k, len(d->v));
}

/* one contact at world point p with surface normal n, depth below the surface. 0.1.46: vo, the velocity of what it
 * touches (a limb of a ragdoll: the shared physics world); posK how much of the depth is undone at once */
static void contact(Door* d, const V3 R[3], V3 p, V3 n, float depth, V3 vo = V3{0, 0, 0}, float posK = 0.9f)
{
    V3 r = p - d->x;
    V3 vr = d->v + cross(d->w, r) - vo;
    float vn = dot(vr, n);
    if (vn < 0) {
        V3 rn = cross(r, n);
        float k = 1.0f + dot(n, cross(inv_inertia_world(d, R, rn), r));
        float e = vn < -1.0f ? g_bounce : 0.0f;
        float j = -(1.0f + e) * vn / k;
        d->v = d->v + n * j; d->w = d->w + inv_inertia_world(d, R, cross(r, n * j));
        vr = d->v + cross(d->w, r) - vo;
        V3 vt = vr - n * dot(vr, n); float vtl = len(vt);
        if (vtl > 1e-4f) {
            V3 t = vt * (1.0f / vtl), rt = cross(r, t);
            float kt = 1.0f + dot(t, cross(inv_inertia_world(d, R, rt), r));
            float jt = vtl / kt; if (jt > MU * j) jt = MU * j;
            d->v = d->v - t * jt; d->w = d->w - inv_inertia_world(d, R, cross(r, t * jt));
        }
    }
    if (depth > 0) d->x = d->x + n * (depth * posK);
}

/* 0.1.46: the limbs of ragdolls (overpressure_drag, through the shared physics world), fetched once a frame: a thrown door
 * meets a body lying in its way and bounces off it instead of passing through. Three points along each limb, each a
 * ball of the limb's radius, against the door's box; the door gives way softly (the body is pushed out of the door on
 * its own side, by overpressure_drag). */
static OpfxPhysCap g_dcap[OPFX_PHYS_MAXCAP]; static int g_dcapN;
static bool g_bodyHits = true, g_bodyPush = true, g_publish = true;
static V3 fv(const float* f) { return v3(f[0], f[1], f[2]); }
static void door_vs_limbs(Door* d, const V3 R[3])
{
    float dr = len(d->he);
    for (int c = 0; c < g_dcapN; c++) {
        const OpfxPhysCap& k = g_dcap[c];
        V3 a = fv(k.a), b = fv(k.b), m = (a + b) * 0.5f;
        float reach = len(b - a) * 0.5f + k.r + dr;
        if (dot(m - d->x, m - d->x) > reach * reach) continue;
        for (int s = 0; s < 3; s++) {
            V3 q = a + (b - a) * (s * 0.5f);
            V3 l = unrot(R, q - d->x);
            V3 cl = v3(l.x < -d->he.x ? -d->he.x : l.x > d->he.x ? d->he.x : l.x,
                       l.y < -d->he.y ? -d->he.y : l.y > d->he.y ? d->he.y : l.y,
                       l.z < -d->he.z ? -d->he.z : l.z > d->he.z ? d->he.z : l.z);
            V3 df = l - cl; float dist = len(df), depth; V3 out;   /* out: from the door towards the limb */
            if (dist > 1e-4f) { if (dist >= k.r) continue; out = rot(R, df * (1.0f / dist)); depth = k.r - dist; }
            else {   /* the limb's middle inside the box: out through the nearest face */
                float pen[3] = { d->he.x - fabsf(l.x), d->he.y - fabsf(l.y), d->he.z - fabsf(l.z) };
                int i = pen[0] <= pen[1] && pen[0] <= pen[2] ? 0 : pen[1] <= pen[2] ? 1 : 2;
                float sg = (i == 0 ? l.x : i == 1 ? l.y : l.z) < 0 ? -1.0f : 1.0f;
                out = R[i] * sg; depth = pen[i] + k.r;
                if (i == 0) cl.x = sg * d->he.x; else if (i == 1) cl.y = sg * d->he.y; else cl.z = sg * d->he.z;
            }
            contact(d, R, d->x + rot(R, cl), out * -1.0f, depth, fv(k.v), 0.3f);
        }
    }
}

static bool substep(Door* d, const void* w, float h)
{
    d->v.y -= G * h;
    d->v = d->v * (1.0f - 0.05f * h); d->w = d->w * (1.0f - 0.3f * h);
    d->x = d->x + d->v * h;
    Q dq = { d->w.x, d->w.y, d->w.z, 0 }, q = d->q;   /* q += 0.5 * (w, 0) * q * h */
    q.x += 0.5f * h * (dq.w * d->q.x + dq.x * d->q.w + dq.y * d->q.z - dq.z * d->q.y);
    q.y += 0.5f * h * (dq.w * d->q.y - dq.x * d->q.z + dq.y * d->q.w + dq.z * d->q.x);
    q.z += 0.5f * h * (dq.w * d->q.z + dq.x * d->q.y - dq.y * d->q.x + dq.z * d->q.w);
    q.w += 0.5f * h * (dq.w * d->q.w - dq.x * d->q.x - dq.y * d->q.y - dq.z * d->q.z);
    float ql = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w); q.x /= ql; q.y /= ql; q.z /= ql; q.w /= ql; d->q = q;
    V3 R[3]; q_to_r(d->q, R);
    bool touched = false;
    for (int i = 0; i < 8; i++) {
        V3 p = d->x + rot(R, v3(i & 1 ? d->he.x : -d->he.x, i & 2 ? d->he.y : -d->he.y, i & 4 ? d->he.z : -d->he.z));
        /* walls and objects: along the corner's path this step */
        V3 mv = p - d->corner[i]; float ml = len(mv);
        if (w && ml > 1e-4f && !d->clearing) {
            V3 u = mv * (1.0f / ml); float t; V3 n;
            if (ray(w, d->corner[i], u, ml, d->id, &t, &n) && dot(n, u) < 0) {
                V3 hit = d->corner[i] + u * t;
                contact(d, R, p, n, dot(hit - p, n) + 0.005f); touched = true;
                p = d->x + rot(R, v3(i & 1 ? d->he.x : -d->he.x, i & 2 ? d->he.y : -d->he.y, i & 4 ? d->he.z : -d->he.z));
            }
        }
        /* the floor */
        if (p.y < d->floorY) { contact(d, R, p, v3(0, 1, 0), d->floorY - p.y); touched = true; }
    }
    if (g_dcapN) door_vs_limbs(d, R);   /* 0.1.46 */
    corners(d, R, d->corner);
    return touched;
}

static void door_apply(Door* d)
{
    /* code check B2: never write a NaN pose into the collision tree */
    if (!isfinite(d->x.x + d->x.y + d->x.z + d->q.x + d->q.y + d->q.z + d->q.w)) return;
    V3 R[3]; q_to_r(d->q, R);
    V3 o = d->x - rot(R, d->cl);
    float q[4] = { d->q.x, d->q.y, d->q.z, d->q.w };
    alignas(16) float m3[16]; g_quatToM3(q, m3);
    void* e = d->e;
    g_setTransformRaw(e, &o.x, m3, d->scale);
    /* so the game's interpolation towards the server's swinging door lands here too */
    memcpy((unsigned char*)e + o_srcOrigin, &o, 12); memcpy((unsigned char*)e + o_dstOrigin, &o, 12);
    memcpy((unsigned char*)e + o_srcRot, q, 16); memcpy((unsigned char*)e + o_dstRot, q, 16);
    if (o_moved >= 0) F<bool>(e, o_moved) = true;
}

static void door_step(Door* d, float dt)
{
    if (d->asleep || dt <= 0) return;
    if (dt > 0.05f) dt = 0.05f;
    const void* w = world();
    if (d->clearing) {   /* 0.1.14: clear of the frame: now the spin */
        d->clearT += dt;
        float gone = dot(d->x - d->x0, d->out);
        if (gone >= d->clearDist || d->clearT >= 0.4f) {
            d->clearing = false; d->w = d->wLater;
            static int logs; if (logs++ < 6) LOGV("door %u out of the frame: %.2f m in %.2f s", d->id, gone, d->clearT);
            V3 R0[3]; q_to_r(d->q, R0); corners(d, R0, d->corner);   /* wall rays start from here */
        }
    }
    /* the floor under it: a ray down from the centre, else the floor it stood on */
    float t; V3 n;
    if (w && ray(w, d->x + v3(0, 0.3f, 0), v3(0, -1, 0), 4.0f, d->id, &t, &n) && n.y > 0.7f) d->floorY = d->x.y + 0.3f - t;
    else d->floorY = d->floorY0;
    g_dcapN = g_bodyHits ? opfx_phys_get_caps(g_dcap, OPFX_PHYS_MAXCAP, 0.5) : 0;   /* 0.1.46 */
    int steps = (int)ceilf(dt / SUB); float h = dt / steps; bool touched = false;
    for (int s = 0; s < steps; s++) touched |= substep(d, w, h);
    if (touched) d->w = d->w * (1.0f - 2.0f * dt);   /* scraping along the floor */
    /* 0.1.2: a door that comes down on its edge or end tips over onto its face (a slab balanced on 6 cm never stays
     * up). Pushed the way its top already leans, else a side picked at launch; after 4 s it may rest as it is
     * (propped against a wall). */
    V3 R[3]; q_to_r(d->q, R);
    V3 face = R[d->thin];
    bool flat = fabsf(face.y) > 0.8f;
    if (!flat && touched && d->tipT < 4.0f) {
        d->tipT += dt;
        V3 nh = v3(face.x, 0, face.z); nh = norm(nh, v3(1, 0, 0));
        V3 top = R[0]; float best = fabsf(R[0].y);
        for (int i = 1; i < 3; i++) if (i != d->thin && fabsf(R[i].y) > best) { best = fabsf(R[i].y); top = R[i]; }
        if (top.y < 0) top = top * -1.0f;
        float lean = dot(top, nh);
        float sgn = fabsf(lean) > 0.03f ? (lean > 0 ? 1.0f : -1.0f) : d->tipSign;
        d->w = d->w + cross(v3(0, 1, 0), nh) * (sgn * 6.0f * dt);   /* tips the top towards sgn * nh */
    }
    if (touched && len(d->v) < 0.08f && len(d->w) < 0.15f && (flat || d->tipT >= 4.0f)) d->still += dt; else d->still = 0;
    /* 0.1.15: it never quite stops (a slab rocking on the floor's bumps, friction creeping it along): once it has
     * been slow on the floor for 1.5 s, or 10 s after the blast whatever it is doing, it is laid to rest for good */
    d->age += dt;
    if (touched && len(d->v) < 0.35f && len(d->w) < 0.8f && (flat || d->tipT >= 2.0f)) d->slowT += dt; else d->slowT = 0;
    if (d->still > 0.3f || d->slowT > 1.5f || d->age > 10.0f) {
        d->asleep = true; d->v = d->w = v3(0, 0, 0);
        static int logs; if (logs++ < 6) LOGV("door %u at rest after %.1f s", d->id, d->age);
    }
    if (d->x.y < d->floorY0 - 10.0f) { d->asleep = true; d->x.y = d->floorY0 + d->he.y; }
}

/* ---------------- hooks ---------------- */
/* Door_Server::TakeDamage(this, Damage) (the Damage passed by address): the same test the game makes before the
 * charge's blow-open, plus "was it a charge" */
/* 0.1.12: the door Door_Server::TakeDamage is working on, while it runs: an Open from inside it is a blast (grenade,
 * explosion) and slams the door like a kick */
static void* g_dmgDoor;
static float g_shotsToBreak = 30.0f; static int64_t g_dmgBullet = 0;   /* 0.1.17 */
static bool g_halfOk; static int32_t o_locked = -1;   /* 0.5.0: breaking in half works (its symbols and offsets found) */
struct ShotCount { uint32_t id; int n; };
#define NSHOTS 32
static ShotCount g_shots[NSHOTS]; static int g_shotsNext;
static void shot_nudge(void* s, V3 from, V3 hit);
static void take_damage_post(DK2ML_Regs* r, void* u) { (void)r; (void)u; g_dmgDoor = NULL; g_halfNow = NULL; }
static int take_damage_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    unsigned char* door = (unsigned char*)r->rcx; unsigned char* dmg = (unsigned char*)r->rdx;
    g_dmgDoor = door;
    if (!g_on || !door || !dmg) return DK2ML_CALL_ORIGINAL;
    /* 0.1.17: shot to pieces: every bullet on a door is counted; at g_shotsToBreak the next one is passed on as the
     * smallest explosive hit (1 damage, under its health), which the game answers the way it does a charge: the door
     * opened on the server (Door_Server::Open, by tool), so the way through is clear; and the client door is thrown
     * gently away from the shooter: off its hinges, it falls */
    if (F<int32_t>(dmg, o_dmgType) == (int32_t)g_dmgBullet) shot_nudge(door, F<V3>(dmg, o_dmgFrom), F<V3>(dmg, o_dmgHit));   /* 0.1.36 */
    if (F<int32_t>(dmg, o_dmgType) == (int32_t)g_dmgBullet && g_shotsToBreak > 0) {
        uint32_t id = F<uint32_t>(door, o_id);
        ShotCount* sc = NULL; for (auto& x : g_shots) if (x.id == id) { sc = &x; break; }
        if (!sc) { sc = &g_shots[g_shotsNext]; g_shotsNext = (g_shotsNext + 1) % NSHOTS; sc->id = id; sc->n = 0; }
        { static int seen; if (seen++ < 3) LOGV("door %u: bullet %d of %d to break it", id, sc->n + 1, (int)g_shotsToBreak); }
        if (++sc->n < (int)g_shotsToBreak || !(F<float>(door, o_health) > 1.0f)) return DK2ML_CALL_ORIGINAL;
        sc->id = 0;
        F<int32_t>(dmg, o_dmgType) = (int32_t)g_dmgExplosive; F<float>(dmg, o_dmgAmount) = 1.0f;
        V3 c = F<V3>(door, o_origin);
        const unsigned char* owner = F<const unsigned char*>(dmg, o_dmgOwner);
        V3 from = owner ? F<V3>((void*)owner, o_origin) : F<V3>(dmg, o_dmgFrom);
        V3 away = c - from; away.y = 0;
        Pending* p = &g_pend[0];
        for (auto& x : g_pend) if (!x.id || GetTickCount() - x.tick > 3000) { p = &x; break; }
        p->id = id; p->away = away; p->tick = GetTickCount(); p->f = 0.25f;
        static int logs; if (logs++ < 6) LOGV("door %u shot off its hinges after %d bullets", id, (int)g_shotsToBreak);
        return DK2ML_CALL_ORIGINAL;
    }
    if (F<int32_t>(dmg, o_dmgType) != (int32_t)g_dmgExplosive) return DK2ML_CALL_ORIGINAL;
    const unsigned char* wpn = F<const unsigned char*>(dmg, o_dmgWeapon);
    int wt = wpn ? *(const int32_t*)(wpn + o_eqType) : -1;
    /* 0.5.4: a charge's damage on the door is held under its health, so the game doesn't shatter it before the tiers
     * below decide (the user: door charges "are still vaporizing doors": a Door Charge does 100, a door has 100). Only
     * the vaporizing tier shatters it now. Anything else that out-damages the door (a grenade) still shatters it. */
    bool isCharge = wpn && wt == (int)g_eqCharge;
    if (isCharge && g_on && !(F<float>(door, o_health) > F<float>(dmg, o_dmgAmount))) {
        float hp = F<float>(door, o_health);
        if (hp > 1.0f) { F<float>(dmg, o_dmgAmount) = hp - 1.0f; static int logs; if (logs++ < 6) LOGV("door %u: the charge's damage held under its health (%.0f), so its force decides", F<uint32_t>(door, o_id), hp); }
    }
    if (!(F<float>(door, o_health) > F<float>(dmg, o_dmgAmount))) return DK2ML_CALL_ORIGINAL;   /* it shatters instead */
    static int logs; if (logs++ < 6) LOGV("door %u: explosive damage %.0f (health %.0f), weapon type %d", F<uint32_t>(door, o_id), F<float>(dmg, o_dmgAmount), F<float>(door, o_health), wt);
    if (wpn && wt != (int)g_eqCharge) return DK2ML_CALL_ORIGINAL;
    /* 0.4.0 (the user, 2026-12-13): "We arn't going to blow doors off their hinges anymore with all of them". By the
     * charge's physicsDetonationForce:
     *    0-50  pushed open 20-50 % of the way, on its hinges (Slap Charge 25)
     *   51-100 pushed all the way open; a 25 % chance it breaks in half or falls out of the frame instead (Door Charge 80)
     *  101-150 falls out of the frame or breaks in half, half and half (Demo Charges 150)
     *  151+    blown off its hinges (thrown) or vaporized (the game's shatter), half and half (Breaching / Wall
     *          Breach Charge 200; 0.5.8, the user: "make 151-175+ vaporized or blown off its hinges 50/50")
     * (0.5.0: the user, "change the numbers to 0-50, 51-100 and so on": each range takes its top number) 
     * Breaking is the game's own: more damage than the door's health shatters it into its broken pieces (every door
     * in the game has a Breakable). Falling out of the frame is a throw at a quarter of the push: it drops off its
     * hinges. A charge without the value (another mod's) is thrown as before. */
    uint32_t did = F<uint32_t>(door, o_id);
    int force = charge_force(wpn);
    if (force >= 0 && !g_allThrow) {
        /* 0.5.20 (the user: "We should add 15% failed breach chance (door blown in half) to 50-100"): 51-100 breaks it in
         * half 15 % of the time (12.5 % before), falls out of its frame 12.5 % as before, fully open the rest (72.5 %) */
        float r100 = frand();
        int kind = force <= 50 ? 0 : force <= 100 ? (r100 < 0.15f ? 3 : r100 < 0.275f ? 2 : 1) : force <= 150 ? (frand() < 0.5f ? 3 : 2) : (frand() < 0.5f ? 4 : 5);
        static const char* kn[] = { "pushed part way open", "pushed fully open", "falls out of its frame", "broken in half", "blown off its hinges", "vaporized" };
        static int tl; if (tl++ < 12) LOGV("door %u: charge force %d: %s", did, force, kn[kind]);
        if (kind == 0) {
            Want* w = &g_want[0];
            for (auto& x : g_want) if (x.id == did || !x.id || GetTickCount() - x.tick > 15000) { w = &x; break; }
            w->id = did; w->ang = 0; w->frac = frange(0.2f, 0.5f); w->tick = GetTickCount();
            return DK2ML_CALL_ORIGINAL;
        }
        if (kind == 1) return DK2ML_CALL_ORIGINAL;   /* the game's swing, slammed into the wall as a blast (a loose door) */
        if (kind == 3 && g_halfOk) {   /* 0.5.0: broken in half: it stays shut (its Open below is refused), unlocked for a kick */
            Half* h = half_find(did); if (!h) { for (auto& x : g_half) if (!x.id) { h = &x; break; } } if (!h) h = &g_half[0];
            bool wasHalf = h->id == did;
            if (!wasHalf) { h->id = did; h->cut = frange(0.5f, 0.62f); h->seed = frange(0.0f, 100.0f); }
            h->failed = true; h->settled = false;
            if (o_locked >= 0) F<bool>(door, o_locked) = false;
            /* 0.5.7: swung 10 % (the weak charge's cut), shut again there once it has */
            Want* w = &g_want[0];
            for (auto& x : g_want) if (x.id == did || !x.id || GetTickCount() - x.tick > 15000) { w = &x; break; }
            w->id = did; w->ang = 0; w->frac = frange(0.08f, 0.12f); w->tick = GetTickCount();
            g_halfNow = door;
            return DK2ML_CALL_ORIGINAL;
        }
        if (kind == 3 || kind == 5) { F<float>(dmg, o_dmgAmount) = F<float>(door, o_health) + 1.0f; return DK2ML_CALL_ORIGINAL; }
    }
    /* away from the charge: from whoever set it, else from the blast's origin */
    V3 c = F<V3>(door, o_origin);
    const unsigned char* owner = F<const unsigned char*>(dmg, o_dmgOwner);
    V3 from = owner ? F<V3>((void*)owner, o_origin) : F<V3>(dmg, o_dmgFrom);
    V3 away = c - from; away.y = 0;
    if (len(away) < 0.05f) away = F<V3>(dmg, o_dmgHit) - F<V3>(dmg, o_dmgFrom);
    Pending* p = &g_pend[0];
    for (auto& x : g_pend) if (!x.id || GetTickCount() - x.tick > 3000) { p = &x; break; }
    p->id = F<uint32_t>(door, o_id); p->away = away; p->tick = GetTickCount();
    p->f = !g_allThrow && force > 50 && force <= 150 ? frange(0.2f, 0.3f) : charge_force_k(wpn);   /* 0.4.0: falling out of the frame */
    return DK2ML_CALL_ORIGINAL;
}

/* ---------------- the client side ----------------
 * 0.1.1: driven from the FRAME event. 0.1.0 waited for Door_Client::Update and read `this` from rcx in the post
 * callback, where rcx no longer holds it (a volatile register): no door was ever taken over. The step's dt is the game's
 * own client dt for this frame (the largest Human_Client::Update dt seen since the last frame: 0 while paused, scaled
 * by slow motion). The pose is put back after anything that may have moved the door: FRAME itself, the door's own
 * update and its network state read (the server's door swinging open). */
static unsigned char* g_doorList; static int g_frameDt, g_doorUpdates;
static unsigned char* find_by_id(unsigned char* list, uint32_t id)
{
    if (!list) return NULL;
    unsigned char* n = *(unsigned char**)(list + 8);
    for (int guard = 0; n && n != list && guard < 8192; guard++) {
        unsigned char* e = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (e && *(uint32_t*)(e + o_id) == id) return e;
    }
    return NULL;
}
/* 0.1.93: dk2ml's frame event stops for the rest of the session after a mod is ticked or unticked in the Mods menu (seen
 * 2026-12-09, dk2ml 2.0.2). Then the per-frame step runs from the clients' human updates instead, at most every 10 ms, once the event has been
 * missing for a quarter of a second. */
static void on_frame(const DK2ML_Event* e, void* u);
static unsigned long g_frameEvTick, g_frameFallTick;
static void frame_watchdog(void)
{
    unsigned long now = GetTickCount();
    if (!g_frameEvTick || now - g_frameEvTick < 250 || now - g_frameFallTick < 10) return;
    g_frameFallTick = now;
    static int logs; if (logs++ < 3) api->Log("dk2ml's frame event hasn't come for %lu ms: running the per-frame step from the human updates", now - g_frameEvTick);
    on_frame(NULL, NULL);
}
static int human_update_pre(DK2ML_Regs* r, void* u) { (void)u; frame_watchdog(); int d = (int)(int32_t)(uint32_t)r->rdx; if (d > g_frameDt && d < 1000) g_frameDt = d; return DK2ML_CALL_ORIGINAL; }

/* ---------------- kicked doors bounce off the wall (0.1.2; on the server since 0.1.6) ----------------
 * The game swings a kicked door open on the server (Door_Server::Open, BY_KICK): m_doorTimer counts the swing down
 * while Door_Server::Update turns it from m_fStartAngle to m_fTargetAngle (degrees) about a pivot that slides towards
 * the hinge, and sets its pose, collision and pathfinding. When the timer runs out the door stands at the wall (or as
 * far as it opens) and the game leaves its pose alone.
 * Here, at that moment, the door bounces back off what stopped it and swings free on its hinge: a random share of
 * the speed it hit with (25-60 %), random hinge friction, so it may drift a long way, knock against the wall again or
 * swing back against the frame. Its pose is set on the SERVER door the way the game's own update sets it (pathfinding
 * out and back in, transform, flags, collision shape, the network's changed mark), so it blocks movement and sight
 * where it is drawn, and the client simply follows. m_fCurrentAngle and m_fTargetAngle follow too, so a later close
 * starts from where the door really is. The turn is about the door's hinge edge (of its two upright edges, the one
 * that moved least during the swing). Kicked again or closed while swinging: the game takes over at once.
 * 0.1.2-0.1.5 did this on the client only: drawn, but not where the door blocked anything. */
static bool g_kickOn = true; static float g_kickBounce = 1.0f;
static bool g_handOn = true;   /* 0.1.10: doors opened by hand or with a tool go live on their hinges too */
/* how fast someone is moving (m/s, level), from where they were at least 30 ms ago: by id, a small table */
static struct Mover { uint32_t id; V3 p, v; double t; } g_mov[256];
static double now_s(void) { static LARGE_INTEGER f; LARGE_INTEGER c; if (!f.QuadPart) QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c); return (double)c.QuadPart / (double)f.QuadPart; }
typedef void (*FovDataFn)(void*, int); static FovDataFn g_fovData;   /* Entity_Common::UpdateFOVData */
/* code check C3: walking speed in game seconds, so slow motion doesn't stop people pushing doors. The clock moves by
 * Door_Server::Update's dt once per server tick (the doors of one tick are updated within a millisecond); with no
 * server ticks for half a second it falls back to real time. */
static double g_gameS, g_gameWall;
static void game_clock_step(float dt) { static double last; double w = now_s(); if (w - last > 0.002) { g_gameS += dt; g_gameWall = w; } last = w; }
static double game_s(void) { return g_gameWall > 0 && now_s() - g_gameWall < 0.5 ? g_gameS : now_s(); }
static V3 human_vel(uint32_t id, V3 p)
{
    double t = game_s(); Mover* m = NULL; Mover* old = &g_mov[0];
    for (auto& x : g_mov) { if (x.id == id && x.t > 0) { m = &x; break; } if (x.t < old->t) old = &x; }
    if (!m || t - m->t > 1.0) { m = m ? m : old; m->id = id; m->p = p; m->v = v3(0, 0, 0); m->t = t; return m->v; }
    if (t - m->t >= 0.03) { V3 d = p - m->p; d.y = 0; m->v = d * (float)(1.0 / (t - m->t)); m->p = p; m->t = t; }
    return m->v;
}
static int64_t g_byKick = 1, g_byHand = 0;
/* 0.1.19: the hand push. Someone walking into a loose door pushes it with their hand: the server keeps the door at arm's
 * length (HAND_REACH from their middle) and notes who touched which door; OVERPRESSURE Misc bends their left arm to it
 * (2026-12-13; before that, here). */
static bool hook(const char* name, DK2ML_PreFn pre, DK2ML_PostFn post, void* user = NULL);
static const float HAND_REACH = 0.55f;
static struct Touch { uint32_t human, door; double t; } g_touch[16];
static void touch_note(uint32_t human, uint32_t door)
{
    double t = now_s(); Touch* slot = NULL;
    for (auto& x : g_touch) if (x.human == human) { slot = &x; break; }
    if (!slot) for (auto& x : g_touch) if (!x.human || t - x.t > 2.0) { slot = &x; break; }
    if (slot) { slot->human = human; slot->door = door; slot->t = t; }
}
static bool touch_recent(uint32_t human, uint32_t door) { double t = now_s(); for (auto& x : g_touch) if (x.human == human && x.door == door && t - x.t < 0.3) return true; return false; }
static const OpfxDoorHand* misc_hand(void);   /* OVERPRESSURE Misc's hand on doors, or NULL */
static void touch_drop(uint32_t human) { for (auto& x : g_touch) if (x.human == human) x.t = 0; }
/* about to shoot: the server's target list (enemies being engaged) not empty, or aiming down the sights */
static int32_t o_targets = -1, o_listCount = -1, o_adsS = -1;
static bool engaged(void* h)
{
    if (o_adsS >= 0 && F<bool>(h, o_adsS)) return true;
    return o_targets >= 0 && o_listCount >= 0 && F<int32_t>((unsigned char*)h + o_targets, o_listCount) > 0;
}
static unsigned char* g_doorListS; static unsigned char* g_humansS;
static int32_t o_doorTimer = -1, o_doorTime = -1, o_curAngle = -1, o_tgtAngle = -1, o_startAngle = -1, o_doorState = -1, o_canClose = -1;
static int64_t g_stateClosing = 3;
typedef void (*EntIntFn)(void* self, int what);
static EntIntFn g_updPathData;
static SetTransformRawFn g_setTransform;   /* 0.6.3: Entity_Common::SetTransform(origin, axes, scale) */
struct Kick {
    void* s; uint32_t id; int state;    /* the server door; 0 swinging, 1 free on its hinge */
    int wa; V3 cl, he;                  /* the door's width axis and box */
    V3 edge0[2];                        /* its two upright edges where the kick found them */
    float yaw0, angle0, turned, swing, t, vHit;
    float angleHit, degPerRad;          /* the game's angle at the wall, and how it follows our turn */
    float e, eWall, fric, closeAt;      /* this kick's dice: bounce, knock on the wall, hinge friction, the frame */
    V3 pivot; float phi, phiV;          /* the turn from the wall pose, about pivot */
    V3 baseO, baseA[3];                 /* the pose at the wall */
    float scale;
    V3 farDir0; float width;            /* 0.1.7: from the hinge to the free edge at the wall pose (level), its length */
    bool hand;                          /* opened by hand or with a tool, not kicked: no slam, just loose on its hinges */
    bool blast;                         /* 0.1.12: blown open by an explosion (not a charge): slammed, like a kick */
    bool exact;                         /* 0.3.0: opened to an angle set on the order's dial: it stays there (no drift) */
    bool goalOn; float goalPhi;         /* 0.3.0: an Open order on a loose door: it is swung to goalPhi */
    bool hasLast, firstHit; float lastAng;   /* 0.3.7: the game's swing measured each tick; the first knock on the wall is the kick's */
    bool easeOn; float decel, fullTgt, vEnd; bool hasFull;   /* 0.3.10: a dial open eases to its angle (decel rad/s^2); fullTgt the game's own full-open target */
    bool wrote, restLogged, pushed; float wroteAngle, contact;   /* contact: how long someone has been pressed against it */
    /* 0.1.16: kicked into someone: the swing stopped on them; the rest of the way it would have opened (game degrees,
     * then our turn) is where its "wall" is now, so a push can still open it fully */
    bool stopped, prevOk; float extraDeg, extraPhi; V3 prevFd; uint32_t hitId;
    bool pubOk; V3 pubC; float pubYaw; double pubT;   /* 0.1.46: last published centre and turn (its velocity, for the shared world) */
};
#define NK 32
static Kick g_k[NK];
static float wrap_pi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }
static V3 rot_y(V3 v, float a) { float c = cosf(a), s = sinf(a); return v3(v.x * c + v.z * s, v.y, -v.x * s + v.z * c); }
static Kick* kick_find(void* s, uint32_t id) { for (auto& k : g_k) if (k.s == s && k.id == id) return &k; return NULL; }
static void pose_of(void* s, V3* o, V3 a[3])
{
    *o = F<V3>(s, o_origin);
    a[0] = norm(F<V3>(s, o_left), v3(1, 0, 0)); a[1] = norm(F<V3>(s, o_up), v3(0, 1, 0)); a[2] = norm(F<V3>(s, o_fwd), v3(0, 0, 1));
}
static void kick_edges(const Kick* k, V3 o, const V3 a[3], V3 out[2])
{
    for (int i = 0; i < 2; i++) {
        V3 l = k->cl; float sg = i ? 1.0f : -1.0f;
        if (k->wa == 0) l.x += sg * k->he.x; else if (k->wa == 1) l.y += sg * k->he.y; else l.z += sg * k->he.z;
        out[i] = o + rot(a, l);
    }
}
/* the server door's pose turned by phi from the wall pose, the way Door_Server::Update sets one */
/* 0.1.8: the pose the game itself gives the door at an angle (Door_Server::Update's own sums): GetNormalDoorTf(angle),
 * a turn about a pivot that slides from the door's middle to its hinge as it opens, after the door's initial
 * transform; then orthonormalised. 0.1.6-0.1.7 turned the wall pose about the hinge edge instead, which left a gap at
 * the hinge (seen through) the further the door swung back. */
typedef void (*DoorTfFn)(const void* self, float angleDeg, float* m44);
typedef void (*OrthoFn)(float* m3);
static DoorTfFn g_doorTf; static OrthoFn g_ortho; static int32_t o_initPos = -1, o_initOri = -1;
static bool door_pose_at(void* s, float ang, V3* o, float m3[9])
{
    if (!g_doorTf || !g_ortho || o_initPos < 0 || o_initOri < 0) return false;
    alignas(16) float tf[16]; g_doorTf(s, ang, tf);
    const float* R0 = (const float*)((unsigned char*)s + o_initOri); V3 p0 = F<V3>(s, o_initPos); float sc = F<float>(s, o_scale);
    float M0[16] = { R0[0] * sc, R0[1] * sc, R0[2] * sc, p0.x,  R0[3] * sc, R0[4] * sc, R0[5] * sc, p0.y,  R0[6] * sc, R0[7] * sc, R0[8] * sc, p0.z,  0, 0, 0, 1 };
    float P[16];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { float a = 0; for (int n = 0; n < 4; n++) a += M0[i * 4 + n] * tf[n * 4 + j]; P[i * 4 + j] = a; }
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) m3[i * 3 + j] = P[i * 4 + j];
    *o = v3(P[3], P[7], P[11]);
    g_ortho(m3);
    return true;
}
/* 0.6.3 (the game's update of 2026-12-15, game version 115): a server door put at a pose. 0.1.6 read what Door_Server::Update
 * ran for one (path data out, SetTransformRaw, flags, path data in, the physics shape, "moved") and called the pieces one by
 * one; the compiler has since folded two of them (UpdateFlags, UpdateCollisionEntityTransform) into the function that runs
 * them all, Entity_Common::SetTransform, which Door_Server::Update calls. So do we */
static void place_door(void* s, const float* o, const float* m3, float scale)
{
    if (!g_setTransform) return;
    opfx_fov_acquire();   /* the line-of-sight thread reads the physics scene */
    g_setTransform(s, o, m3, scale);   /* ends with the door's own "moved" call */
    opfx_fov_release();
}
static void kick_write(Kick* k)
{
    void* s = k->s;
    float ang = k->angleHit + k->phi * k->degPerRad;
    V3 o; alignas(16) float m3[16];
    if (!door_pose_at(s, ang, &o, m3)) {   /* the old way, if the game's sums aren't to hand */
        o = k->pivot + rot_y(k->baseO - k->pivot, k->phi);
        V3 X = rot_y(k->baseA[0], k->phi), Y = rot_y(k->baseA[1], k->phi), Z = rot_y(k->baseA[2], k->phi);
        Q q = r_to_q(X, Y, Z); float qa[4] = { q.x, q.y, q.z, q.w }; g_quatToM3(qa, m3);
    }
    place_door(s, &o.x, m3, k->scale);
    F<float>(s, o_curAngle) = ang; F<float>(s, o_tgtAngle) = ang;
}

/* 0.1.36: a bullet hitting a loose door turns it on its hinge: the push along the bullet's line times its lever arm
 * from the hinge (a hit near the free edge swings it, one near the hinge hardly moves it). The door's own physics
 * (friction, the wall, the frame) does the rest. */
static float g_shotNudge = 1.0f;
static void shot_nudge(void* s, V3 from, V3 hit)
{
    if (g_shotNudge <= 0) return;
    Kick* k = kick_find(s, F<uint32_t>(s, o_id));
    if (!k || k->state == 0) return;   /* not loose (or still in the game's own swing) */
    V3 co, ca[3], ed[2]; pose_of(s, &co, ca); kick_edges(k, co, ca, ed);
    int hg = len(ed[0] - k->pivot) <= len(ed[1] - k->pivot) ? 0 : 1;
    V3 r = hit - ed[hg]; r.y = 0;
    V3 dir = hit - from; dir.y = 0; dir = norm(dir, v3(0, 0, 0));
    float tau = r.z * dir.x - r.x * dir.z;   /* about +y, the way phi turns (rot_y) */
    float w = k->width > 0.3f ? k->width : 0.9f;
    float dv = g_shotNudge * 0.3f * tau / (w * w / 3.0f + 0.05f);   /* at the free edge, square on: ~0.8 rad/s */
    if (dv > 1.2f) dv = 1.2f; else if (dv < -1.2f) dv = -1.2f;
    if (fabsf(dv) < 0.02f) return;
    k->phiV += dv; k->state = 1; k->restLogged = false;
    static int logs; if (logs++ < 6) LOGV("door %u nudged by a shot %.2f m from its hinge: %+.2f rad/s", k->id, len(r), dv);
}

static bool dial_holds(uint32_t door);   /* 0.3.2: an Open order's dial on this door is up and not let go of */
/* Door_Server::Open(this, from, opener, method, tool): a kick starts the watch */
static int open_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    void* s = (void*)r->rcx; r->scratch[0] = r->rcx; if (!s) return DK2ML_CALL_ORIGINAL;
    uint32_t id = F<uint32_t>(s, o_id);
    Kick* k = kick_find(s, id);
    if (k) k->s = NULL;   /* opened (or closed) again: the game's swing rules */
    if (s == g_halfNow) return DK2ML_CALL_ORIGINAL;   /* 0.5.7: the failed breach's own 10 % swing: no hinge physics */
    { Half* hf = half_find(id);
      if (hf && hf->failed) {
        if ((int64_t)(int32_t)(uint32_t)r->r9 == g_byHand) {   /* 0.5.7: jammed: not opened by hand */
            static int logs; if (logs++ < 6) LOGV("door %u: a failed breach, jammed: not opened by hand (kick it)", id);
            r->rax = 0; return DK2ML_SKIP_ORIGINAL;
        }
        hf->failed = false;   /* kicked, or a tool: an ordinary (broken) door from now on */
        static int logs2; if (logs2++ < 6) LOGV("door %u: the failed breach is forced open (method %d)", id, (int)(int32_t)(uint32_t)r->r9);
      } }
    bool blast = s == g_dmgDoor;   /* blown open (a grenade): slams like a kick */
    bool kick = (int64_t)(int32_t)(uint32_t)r->r9 == g_byKick || blast;
    /* 0.3.2: a door whose Open order's dial is up and not let go of yet stays as it is: opened by hand by anyone else
     * (the trooper on his way to it opened it at once, the user, 2026-12-13) */
    if (!kick && dial_holds(id)) {
        static int logs; if (logs++ < 6) LOGV("door %u: opened by hand while its Open order's dial is up (from %p): held until the dial is let go of", id, (void*)(r->stack[0] - (uint64_t)GetModuleHandleW(NULL)));
        r->rax = 0; return DK2ML_SKIP_ORIGINAL;
    }
    if (kick ? !g_kickOn : !g_handOn) return DK2ML_CALL_ORIGINAL;
    for (auto& x : g_pend) if (x.id == id && GetTickCount() - x.tick < 3000) return DK2ML_CALL_ORIGINAL;   /* blown open by a charge: that door flies */
    if (!k) { for (auto& x : g_k) if (!x.s) { k = &x; break; } }
    if (!k) k = &g_k[0];
    memset(k, 0, sizeof *k); k->s = s; k->id = id;
    float sc = F<float>(s, o_scale); if (!(sc > 0.05f && sc < 20.0f)) sc = 1.0f; k->scale = sc;
    door_box(s, sc, &k->cl, &k->he);
    V3 o, a[3]; pose_of(s, &o, a);
    float hx[3] = { k->he.x, k->he.y, k->he.z }; int thin = hx[0] <= hx[1] && hx[0] <= hx[2] ? 0 : hx[2] <= hx[1] ? 2 : 1;
    k->wa = -1; float best = 2;
    for (int i = 0; i < 3; i++) if (i != thin && fabsf(a[i].y) < best) { best = fabsf(a[i].y); k->wa = i; }
    kick_edges(k, o, a, k->edge0);
    k->yaw0 = atan2f(a[k->wa].x, a[k->wa].z); k->angle0 = F<float>(s, o_curAngle);
    k->hand = !kick; k->blast = blast;
    return DK2ML_CALL_ORIGINAL;
}

/* ---------------- a thrown door stuns whoever it hits (0.1.13) ----------------
 * Each frame a flying door (still moving at 2.5 m/s or more at the point that hits) is tested against everyone who
 * isn't an operator: three points up their body (0.3, 0.9, 1.5 m), each a 0.3 m ball, against the door's box. A hit
 * stuns them (the game's own Human_Server::CmdStun: the stagger, the dropped reload) for 1.5-4 s by how hard the door
 * was going, once per door per person, and takes 40 % of the door's speed. The stun is queued here (the client's
 * frame) and given on the server, at the next Door_Server::Update. */
typedef void (*CmdStunFn)(void* human, int ms);
static CmdStunFn g_cmdStun; static int32_t o_humanType = -1; static int64_t g_goodguy = 0;
static struct { uint32_t id; int ms; } g_stunQ[32]; static int g_stunN;
static void door_hits(Door* d)
{
    if (!g_cmdStun || !g_humansS || o_humanType < 0 || d->asleep) return;
    V3 R[3]; q_to_r(d->q, R);
    unsigned char* n = *(unsigned char**)(g_humansS + 8);
    for (int guard = 0; n && n != g_humansS && guard < 4096; guard++) {
        unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!h || F<float>(h, o_health) <= 0 || F<int32_t>(h, o_humanType) == (int32_t)g_goodguy) continue;
        uint32_t id = F<uint32_t>(h, o_id);
        bool done = false; for (int i = 0; i < d->nHit; i++) if (d->hitIds[i] == id) done = true;
        if (done) continue;
        V3 p = F<V3>(h, o_origin);
        if (len(v3(p.x - d->x.x, 0, p.z - d->x.z)) > len(d->he) + 0.5f) continue;   /* nowhere near */
        for (int k = 0; k < 3; k++) {
            V3 q = p + v3(0, 0.3f + 0.6f * k, 0);
            V3 l = unrot(R, q - d->x);
            if (fabsf(l.x) > d->he.x + 0.3f || fabsf(l.y) > d->he.y + 0.3f || fabsf(l.z) > d->he.z + 0.3f) continue;
            V3 r = q - d->x; float sp = len(d->v + cross(d->w, r));   /* how fast that part of the door is going */
            if (sp < 2.5f) break;
            int ms = (int)(sp * 450.0f); ms = ms < 1500 ? 1500 : ms > 4000 ? 4000 : ms;
            if (g_stunN < 32) { g_stunQ[g_stunN].id = id; g_stunQ[g_stunN].ms = ms; g_stunN++; }
            if (d->nHit < 8) d->hitIds[d->nHit++] = id;
            d->v = d->v * 0.6f; d->w = d->w * 0.7f;   /* the body takes some of it */
            static int logs; if (logs++ < 8) LOGV("thrown door %u hit %u at %.1f m/s: stunned %.1f s", d->id, id, sp, ms * 0.001f);
            break;
        }
    }
}
/* on the server's turn: give the queued stuns */
static void stun_flush(void)
{
    if (!g_stunN) return;
    for (int i = 0; i < g_stunN; i++) {
        unsigned char* n = *(unsigned char**)(g_humansS + 8);
        for (int guard = 0; n && n != g_humansS && guard < 4096; guard++) {
            unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
            if (h && F<uint32_t>(h, o_id) == g_stunQ[i].id) { if (F<float>(h, o_health) > 0) g_cmdStun(h, g_stunQ[i].ms); break; }
        }
    }
    g_stunN = 0;
}

/* ---------------- a kicked door hits whoever is behind it (0.1.16) ----------------
 * Each server tick of the game's kick swing, the arc the door's face swept since the last tick (hinge edge to free
 * edge, plus a body's 0.28 m on the leading side) is tested against everyone alive, operators too (the kicker stands on
 * the other side of the door, behind where it starts). The first one in it is stunned (1.2-3.5 s by how fast the door
 * was going where it met them) and the swing ends there: the game's timer cleared, the door left open at that angle
 * (DOOR_STATE_OPEN), and the bounce code knocks it softly back off the body. Its "wall" is then where the kick would
 * have opened it, so someone walking into it pushes it the rest of the way. */
static bool g_kickHits = true; static int64_t g_stateOpen = 0, g_stateClosed = 1;
static void kick_sweep(Kick* k, void* s)
{
    if (!g_humansS || !g_cmdStun || o_doorState < 0) return;
    V3 o, a[3], ed[2]; pose_of(s, &o, a); kick_edges(k, o, a, ed);
    float m0 = len(ed[0] - k->edge0[0]), m1 = len(ed[1] - k->edge0[1]);
    if (m0 < 0.12f && m1 < 0.12f) return;   /* hasn't moved enough to tell the hinge from the free edge */
    int hg = m0 <= m1 ? 0 : 1;
    V3 hp = ed[hg], fd = ed[1 - hg] - hp; fd.y = 0; float wd = len(fd); if (wd < 0.3f) return;
    V3 d = fd * (1.0f / wd);
    if (!k->prevOk) { V3 f0 = k->edge0[1 - hg] - k->edge0[hg]; f0.y = 0; k->prevFd = norm(f0, d); k->prevOk = true; }
    float th0 = atan2f(k->prevFd.x, k->prevFd.z), sweep = wrap_pi(atan2f(d.x, d.z) - th0);
    k->prevFd = d;
    if (fabsf(sweep) < 1e-4f) return;
    float sg = sweep > 0 ? 1.0f : -1.0f;
    unsigned char* best = NULL; float bestA = 1e9f, bestR = 0;
    unsigned char* n = *(unsigned char**)(g_humansS + 8);
    for (int guard = 0; n && n != g_humansS && guard < 4096; guard++) {
        unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
        if (!h || F<float>(h, o_health) <= 0) continue;
        V3 p = F<V3>(h, o_origin);
        if (p.y < hp.y - 2.5f || p.y > hp.y + 2.5f) continue;
        V3 rel = p - hp; rel.y = 0; float rl = len(rel);
        if (rl < 0.2f || rl > wd + 0.25f) continue;
        float c = asinf(rl > 0.29f ? 0.28f / rl : 0.97f);
        float at = wrap_pi(atan2f(rel.x, rel.z) - th0) * sg;   /* how far into this tick's sweep they stand */
        if (at <= 0.0f || at > fabsf(sweep) + c) continue;     /* behind where the door started this tick, or not reached */
        if (at < bestA) { bestA = at; best = h; bestR = rl; }
    }
    if (!best) return;
    float dur = o_doorTime >= 0 ? F<int32_t>(s, o_doorTime) * 0.001f : 0.3f; if (dur < 0.05f) dur = 0.05f;
    float total = fabsf(F<float>(s, o_tgtAngle) - k->angle0) / 57.2958f;   /* the whole swing, rad */
    float sp = total / dur * 1.4f * (k->blast ? 1.6f : 1.0f) * bestR;       /* m/s where the door meets them */
    int ms = (int)(sp * 600.0f); ms = ms < 1200 ? 1200 : ms > 3500 ? 3500 : ms;
    g_cmdStun(best, ms);
    k->stopped = true; k->hitId = F<uint32_t>(best, o_id);
    float cur = F<float>(s, o_curAngle);
    k->extraDeg = F<float>(s, o_tgtAngle) - cur;
    F<float>(s, o_tgtAngle) = cur; F<int32_t>(s, o_doorTimer) = 0; F<int32_t>(s, o_doorState) = (int32_t)g_stateOpen;
    static int logs; if (logs++ < 8) LOGV("%s door %u hit %u behind it at %.1f m/s: stunned %.1f s, stopped %.0f degrees short",
                                             k->blast ? "blasted" : "kicked", k->id, k->hitId, sp, ms * 0.001f, fabsf(k->extraDeg));
}

/* 0.1.36: a loose door pushed shut plays its own close sound: its template's sfxClose (HashedString: name, then the
 * FNV-1a hash at +8), else "door_close". Entity_Server::PlaySoundOnClient(this, sound hash, delay ms) */
typedef void (*PlaySoundFn)(const void*, uint32_t, uint32_t);
static PlaySoundFn g_playSound; static int o_tplS = -1, o_sfxClose = -1; static bool g_closeSfx = true;
static void close_sound(void* s, uint32_t id)
{
    if (!g_playSound || !g_closeSfx) return;
    uint32_t h = 0xC96E7A7Eu;   /* FNV-1a "door_close" */
    if (o_tplS >= 0 && o_sfxClose >= 0) { unsigned char* t = F<unsigned char*>(s, o_tplS); if (t) { uint32_t th = *(uint32_t*)(t + o_sfxClose + 8); if (th) h = th; } }
    g_playSound(s, h, 100);
    static int logs; if (logs++ < 6) LOGV("door %u close sound %08x", id, h);
}

/* Door_Server::Update(this, int dt ms) */
static int server_update_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; r->scratch[1] = (uint64_t)(uint32_t)r->rdx; return DK2ML_CALL_ORIGINAL; }
static void server_update_post(DK2ML_Regs* r, void* u)
{
    (void)u; void* s = (void*)r->scratch[0]; if (!s) return;
    stun_flush();
    Kick* k = kick_find(s, F<uint32_t>(s, o_id)); if (!k) return;
    float dt = (float)(int32_t)(uint32_t)r->scratch[1] * 0.001f;
    if (dt <= 0) return;
    if (dt > 0.05f) dt = 0.05f;
    game_clock_step(dt);
    k->t += dt;
    if (k->state == 0) {
        if (F<int32_t>(s, o_doorTimer) > 0) {   /* still swinging */
            if (k->t > 4.0f) { k->s = NULL; return; }
            if (!k->hand && !k->stopped && g_kickHits) kick_sweep(k, s);
            /* 0.3.7 (the user: "it snaps into physics after the initial animation has played"): 70 % of the way round, the
             * hinge physics takes the door over at the speed the game's swing has it going, so it carries on into the wall
             * and bounces off it in one motion (it used to stop dead at the wall, then start back at a speed worked out from
             * the swing's average) */
            if ((!k->hand || k->exact) && !k->stopped && k->s) {
                float cur = F<float>(s, o_curAngle), tgt = F<float>(s, o_tgtAngle);
                float rate = k->hasLast ? (cur - k->lastAng) / dt : 0.0f;
                bool had = k->hasLast; k->hasLast = true; k->lastAng = cur;
                float all = tgt - k->angle0, done = cur - k->angle0;
                bool dialOpen = k->exact;   /* 0.4.0: a weak charge's push too */
                if (had && fabsf(all) > (dialOpen ? 5.0f : 20.0f) && done * all > 0 && fabsf(done) >= (dialOpen ? 0.4f : 0.7f) * fabsf(all) && rate * all > 0) {
                    V3 o, a[3]; pose_of(s, &o, a);
                    float turnedNow = wrap_pi(atan2f(a[k->wa].x, a[k->wa].z) - k->yaw0);
                    if (fabsf(turnedNow) > (dialOpen ? 0.08f : 0.3f)) {
                        k->degPerRad = done / turnedNow;
                        k->angleHit = tgt;
                        k->turned = all / k->degPerRad;
                        k->swing = k->turned > 0 ? 1.0f : -1.0f;
                        k->phi = (cur - tgt) / k->degPerRad;
                        /* 0.3.13: the measured rate can be wild (a first tick after Open read 20 degrees in one step: 9 rad/s
                         * for a 32-degree open, which flung the door wide open): held to within half and one and a half
                         * times the swing's own average (its angle over its time) */
                        { float tm = o_doorTime >= 0 ? F<int32_t>(s, o_doorTime) * 0.001f : 0.3f; if (tm < 0.05f) tm = 0.05f;
                          float avg = fabsf(all) / tm, ra = fabsf(rate); ra = ra < 0.5f * avg ? 0.5f * avg : ra > 1.5f * avg ? 1.5f * avg : ra;
                          rate = rate < 0 ? -ra : ra; }
                        k->phiV = rate / k->degPerRad;
                        if (k->phiV * k->swing < 0.5f) k->phiV = k->swing * 0.5f;
                        if (fabsf(k->phiV) > 9.0f) k->phiV = k->swing * 9.0f;
                        if (k->blast) k->phiV *= 1.3f;
                        k->baseO = o; k->baseA[0] = a[0]; k->baseA[1] = a[1]; k->baseA[2] = a[2];
                        V3 now[2]; kick_edges(k, o, a, now);
                        int hinge = len(now[0] - k->edge0[0]) <= len(now[1] - k->edge0[1]) ? 0 : 1;
                        k->pivot = now[hinge];
                        V3 fd = now[1 - hinge] - k->pivot; fd.y = 0; k->width = len(fd); k->farDir0 = rot_y(norm(fd, v3(1, 0, 0)), -k->phi);
                        k->e = frange(0.25f, 0.6f) * g_kickBounce; k->eWall = frange(0.15f, 0.4f); k->fric = frange(0.6f, 1.6f);
                        k->closeAt = -k->turned * 0.45f;
                        k->extraPhi = 0; k->firstHit = true; k->state = 1; k->wrote = false;
                        if (dialOpen) {
                            /* 0.3.10 (the user: it "completely stops at the angle we set ... smoothly drop momentum until that
                             * angle, maybe keeping a tiny bit so it keeps swinging ... a little RNG so every door feels
                             * different"): an even slowing that reaches the dial's angle with a little speed left (0.06-0.3
                             * rad/s), which the hinge's friction (random per door) then lets drift out a few degrees. Its wall
                             * is where the game would have opened it fully */
                            float vEnd = k->blast ? frange(0.15f, 0.6f) : frange(0.06f, 0.3f), v0 = fabsf(k->phiV), d0 = fabsf(k->phi);
                            if (v0 < vEnd + 0.2f) { v0 = vEnd + 0.2f; k->phiV = k->swing * v0; }
                            k->decel = d0 > 0.01f ? (v0 * v0 - vEnd * vEnd) / (2.0f * d0) : 0.0f;
                            k->easeOn = k->decel > 0; k->vEnd = vEnd;
                            k->fric = frange(0.5f, 1.6f);
                            float wallDeg = k->hasFull && k->fullTgt * all > 0 && fabsf(k->fullTgt - k->angle0) > fabsf(all) ? k->fullTgt : tgt + (all > 0 ? 20.0f : -20.0f);
                            k->extraPhi = (wallDeg - tgt) / k->degPerRad;
                            k->firstHit = false; k->closeAt = -k->turned;
                            static int el; if (el++ < 8) LOGV("door %u opened with the dial: easing to %.0f degrees from %.1f rad/s, %.2f rad/s left there, hinge friction %.1f", k->id, tgt, v0, vEnd, k->fric);
                        } else {
                            /* 0.3.11 (the user, of the kick: it "completely stops at the angle", "smoothly drop momentum until
                             * that angle, maybe keeping a tiny bit so it keeps swinging", "a little RNG so every door feels
                             * different"): the same even slowing, to the angle the game swings it to, arriving with a random
                             * share of its speed (a blast keeps more), which knocks it back off there with the kick's bounce */
                            float v0 = fabsf(k->phiV), d0 = fabsf(k->phi);
                            /* 0.3.13 (the user: "more range on the door kick, sometimes it should swing far back to the frame,
                             * other times the door will stay more or less open"): one of three kinds of kick, picked at random.
                             * A dead one (35 %) hardly comes off the wall; a fair one (40 %) swings back part way; a hard one
                             * (25 %) rebounds far, back towards the frame (up to 92 % of the way, past the old 45 % limit:
                             * a door swung nearly shut can be ordered open again now, and people push it) */
                            /* 0.3.14: picked by the speed it comes back off the wall at (0.3.13 picked the speed it arrived
                             * at, and the bounce took most of that away: every kick ended within a few degrees of the wall,
                             * the user: "the door just swings all the way open 100% of the time"). 0.3.16-0.3.17: dead 20 %, fair
                             * 40 %, hard 40 % (the user: "make Dead 0-20%", then "fair to 40% and hard to 40%"). It arrives at that over
                             * the bounce share, so the slowing into the wall is gentler the harder it comes back */
                            float roll = frand(), vBack;
                            if (roll < 0.20f) { vBack = frange(0.05f, 0.4f); k->e = frange(0.15f, 0.35f); k->fric = frange(1.6f, 3.0f); }
                            else if (roll < 0.60f) { vBack = frange(0.8f, 1.8f); k->e = frange(0.3f, 0.55f); k->fric = frange(0.9f, 1.6f); }
                            else { vBack = frange(2.2f, 3.5f); k->e = frange(0.6f, 0.85f); k->fric = frange(0.3f, 0.7f); }   /* most of the way to the frame */
                            if (k->blast) vBack *= 1.3f;
                            vBack *= g_kickBounce;
                            k->closeAt = -k->turned * frange(0.55f, 0.92f);
                            float vEnd = vBack / k->e;
                            if (vEnd > v0 * 0.85f) vEnd = v0 * 0.85f;
                            k->decel = d0 > 0.01f ? (v0 * v0 - vEnd * vEnd) / (2.0f * d0) : 0.0f;
                            k->easeOn = k->decel > 0; k->vEnd = vEnd;
                            static int el; if (el++ < 8) LOGV("%s door %u (%s kick): easing to %.0f degrees from %.1f rad/s, %.2f rad/s left there (bounce %.2f, friction %.1f, back at most %.0f %%)", k->blast ? "blasted" : "kicked", k->id, roll < 0.20f ? "dead" : roll < 0.60f ? "fair" : "hard", tgt, v0, vEnd, k->e, k->fric, fabsf(k->closeAt / k->turned) * 100.0f);
                        }
                        F<float>(s, o_tgtAngle) = cur; F<int32_t>(s, o_doorTimer) = 0; F<int32_t>(s, o_doorState) = (int32_t)g_stateOpen;
                        static int logs; if (logs++ < 8) LOGV("%s door %u taken over mid-swing at %.0f of %.0f degrees, %.1f rad/s: on into the wall", k->blast ? "blasted" : "kicked", k->id, done, all, fabsf(k->phiV));
                        return;
                    }
                }
            }
            return;
        }
        V3 o, a[3]; pose_of(s, &o, a);
        k->turned = wrap_pi(atan2f(a[k->wa].x, a[k->wa].z) - k->yaw0);
        if (fabsf(k->turned) < (k->exact ? 0.05f : 0.3f)) { k->s = NULL; return; }   /* hardly opened: nothing to bounce (0.3.5: one opened a little with the dial stays loose, to be pushed) */
        k->swing = k->turned > 0 ? 1.0f : -1.0f;
        float dur = o_doorTime >= 0 ? F<int32_t>(s, o_doorTime) * 0.001f : 0.3f; if (dur < 0.05f) dur = 0.05f;
        k->vHit = fabsf(k->turned) / dur * 1.4f;   /* the average swing speed, and some: it eases at the start */
        if (k->blast) k->vHit *= 1.6f;   /* the game swings a blown door as slowly as a hand-opened one: the blast hits harder */
        k->baseO = o; k->baseA[0] = a[0]; k->baseA[1] = a[1]; k->baseA[2] = a[2];
        V3 now[2]; kick_edges(k, o, a, now);
        int hinge = len(now[0] - k->edge0[0]) <= len(now[1] - k->edge0[1]) ? 0 : 1;
        k->pivot = now[hinge];
        V3 fd = now[1 - hinge] - k->pivot; fd.y = 0; k->width = len(fd); k->farDir0 = norm(fd, v3(1, 0, 0));
        k->angleHit = F<float>(s, o_curAngle);
        k->degPerRad = fabsf(k->turned) > 0.01f ? (k->angleHit - k->angle0) / k->turned : 57.2958f;
        k->e = frange(0.25f, 0.6f) * g_kickBounce; k->eWall = frange(0.15f, 0.4f); k->fric = frange(1.0f, 3.2f);
        k->closeAt = -k->turned * 0.45f;   /* 0.1.8: never more than 45 % of the way back (it was 97 %: shut doors trapped the AI) */
        float v = k->e * k->vHit; if (v > 6.0f) v = 6.0f;
        if (k->stopped) {   /* 0.1.16: off a body, not a wall: a soft knock back; its wall is where it would have opened to */
            v *= 0.5f;
            k->extraPhi = fabsf(k->degPerRad) > 1.0f ? k->extraDeg / k->degPerRad : 0.0f;
            if (k->extraPhi * k->swing < 0) k->extraPhi = 0;
        }
        if (k->hand) v = frange(0.0f, 0.5f);   /* opened by hand: no slam, it just eases back a touch, or not at all */
        if (k->exact) v = 0;   /* 0.3.0: opened to the angle on the order's dial: it stays there */
        k->phiV = -k->swing * v; k->phi = 0; k->state = v > 0.05f ? 1 : 2;
        static int logs; if (logs++ < 8) LOGV("%s door %u stopped after %.2f rad in %.2f s: back at %.1f rad/s (friction %.1f), loose on its hinges",
                                                 k->hand ? "opened" : k->blast ? "blasted" : "kicked", k->id, k->turned, dur, v, k->fric);
        return;
    }
    /* 0.1.7: the game took the door back (opened or closed it, or set its angle): leave it */
    if (F<int32_t>(s, o_doorTimer) > 0 || (k->wrote && fabsf(F<float>(s, o_curAngle) - k->wroteAngle) > 0.5f)) { k->s = NULL; return; }
    float phi0 = k->phi;
    /* people push it: anyone standing in the door's way turns it just clear of their body (0.32 m), and it keeps part of
     * that speed, so walking into a door that has swung back nearly shut swings it open again */
    float push = 0; bool touching = false;
    const OpfxDoorHand* handIface = misc_hand();   /* 2026-12-13: OVERPRESSURE Misc draws the hand (NULL: off) */
    if (g_humansS) {
        /* the door as it stands: hinge edge (the one nearer the hinge at the wall) and the direction to its free edge */
        V3 co, ca[3], ed[2]; pose_of(s, &co, ca); kick_edges(k, co, ca, ed);
        int hg = len(ed[0] - k->pivot) <= len(ed[1] - k->pivot) ? 0 : 1;
        V3 hp = ed[hg], fd = ed[1 - hg] - hp; fd.y = 0; float wd = len(fd); if (wd < 0.2f) wd = k->width;
        V3 d = norm(fd, rot_y(k->farDir0, k->phi)); float thD = atan2f(d.x, d.z);
        unsigned char* n = *(unsigned char**)(g_humansS + 8);
        for (int guard = 0; n && n != g_humansS && guard < 4096; guard++) {
            unsigned char* h = *(unsigned char**)(n + 24); n = *(unsigned char**)(n + 8);
            if (!h || F<float>(h, o_health) <= 0) continue;
            V3 p = F<V3>(h, o_origin);
            if (p.y < hp.y - 2.5f || p.y > hp.y + 2.5f) continue;
            V3 rel = p - hp; rel.y = 0; float rl = len(rel);
            /* 0.1.19: with the hand push on, the door is kept at arm's length (the hand meets it, not the body) */
            /* 0.1.29: arm's length only while their hand is drawn on it (no natural arm pose: the body pushes, at 0.32 m) */
            const float R = handIface && handIface->Shown(F<uint32_t>(h, o_id)) ? HAND_REACH : 0.32f;
            /* 0.1.20: the hand stays on the door for the whole time they walk into or along it within reach, not only on
             * the ticks it still has to give way (0.1.19: a hand that came and went in tens of milliseconds) */
            if (handIface && rl > 0.05f) {   /* 2026-12-13: only while OVERPRESSURE Misc draws hands on doors */
                float al = dot(rel, d); al = al < 0.1f ? 0.1f : al > wd - 0.05f ? wd - 0.05f : al;
                V3 cp = hp + d * al; cp.y = p.y;
                V3 toD = cp - p; float perp = len(toD);
                if (perp < HAND_REACH + 0.12f && rl < wd + HAND_REACH) {
                    V3 hv0 = human_vel(F<uint32_t>(h, o_id), p); float hs0 = len(hv0);
                    uint32_t hid = F<uint32_t>(h, o_id);
                    /* 0.1.23: a hand already on the door stays there while they stand still; anyone about to shoot
                     * (a target, or aiming down the sights) takes it off */
                    if (engaged(h)) touch_drop(hid);
                    else if (hs0 > 0.2f ? dot(hv0, toD) > -0.3f * hs0 * perp : touch_recent(hid, k->id)) touch_note(hid, k->id);
                }
            }
            if (rl < 0.05f || rl > wd + R) continue;
            float c = asinf(rl > R + 0.01f ? R / rl : 0.97f);
            if (rl > wd) { V3 tip = hp + d * wd; tip.y = p.y; if (len(p - tip) > R) continue; }
            float diff = wrap_pi(atan2f(rel.x, rel.z) - thD);
            if (fabsf(diff) >= c) continue;
            float need = diff > 0 ? diff - c : diff + c;   /* turn the door this much to clear them */
            /* 0.1.10: only someone walking into it pushes it (the one who just opened it stands beside it) */
            V3 hv = human_vel(F<uint32_t>(h, o_id), p); float hs = len(hv);
            if (hs < 0.25f) continue;
            V3 t = v3(rel.z, 0, -rel.x) * ((need > 0 ? 1.0f : -1.0f) / rl);   /* where that turn moves the door, at them */
            if (dot(hv, t) < 0.15f * hs) continue;
            /* 0.3.15 (the user: an enemy walked into a door, which then closed due to the physics, and walked on through it):
             * someone heading through the doorway who would push the door shut in front of themselves swings it open out of
             * their way instead (they take it by the edge), so a door never shuts on someone walking through it */
            if (need * k->swing < 0) {
                V3 ds = rot_y(k->farDir0, -k->turned); V3 nn = v3(ds.z, 0, -ds.x);
                float along = dot(rel, ds), across = dot(rel, nn), vAcross = dot(hv, nn);
                if (along > -0.2f && along < wd + 0.2f && fabsf(across) < 1.2f && across * vAcross < 0) {
                    if (k->phiV * k->swing < 2.5f) { k->phiV = k->swing * 2.5f; k->state = 1; k->restLogged = false; k->goalOn = false; k->easeOn = false; }
                    static int logs; if (logs++ < 6) LOGV("door %u: someone walking through the doorway would push it shut on themselves: swung open out of their way", k->id);
                    continue;
                }
            }
            touching = true;
            if (fabsf(need) > fabsf(push)) push = need;
        }
        /* 0.1.46: bodies push it too: the limbs of a ragdoll (a body dragged into it, from the shared physics world),
         * three points along each, each as wide as the limb, moving into the door's way. They don't count as someone
         * pressed against it (no swing to the wall): the body is pushed back out of a door that can't give, by overpressure_drag. */
        if (g_bodyPush) {
            static OpfxPhysCap caps[OPFX_PHYS_MAXCAP]; static int nc; static double capT;
            double tn = now_s(); if (tn - capT > 0.004) { capT = tn; nc = opfx_phys_get_caps(caps, OPFX_PHYS_MAXCAP, 0.5); }
            for (int c = 0; c < nc; c++) {
                const OpfxPhysCap& cp = caps[c];
                V3 hv = fv(cp.v); hv.y = 0; float hs = len(hv);
                if (hs < 0.2f) continue;
                const float R = cp.r + 0.02f;
                for (int s = 0; s < 3; s++) {
                    V3 p = fv(cp.a) + (fv(cp.b) - fv(cp.a)) * (s * 0.5f);
                    if (p.y < hp.y - 1.15f || p.y > hp.y + 1.15f) continue;
                    V3 rel = p - hp; rel.y = 0; float rl = len(rel);
                    if (rl < 0.05f || rl > wd + R) continue;
                    float c2 = asinf(rl > R + 0.01f ? R / rl : 0.97f);
                    if (rl > wd) { V3 tip = hp + d * wd; tip.y = p.y; if (len(p - tip) > R) continue; }
                    float diff = wrap_pi(atan2f(rel.x, rel.z) - thD);
                    if (fabsf(diff) >= c2) continue;
                    float need = diff > 0 ? diff - c2 : diff + c2;
                    V3 t = v3(rel.z, 0, -rel.x) * ((need > 0 ? 1.0f : -1.0f) / rl);
                    if (dot(hv, t) < 0.15f * hs) continue;
                    if (fabsf(need) > fabsf(push)) push = need;
                    static int logs; if (logs++ < 4) LOGV("door %u pushed by a dragged body's limb (%.0f degrees)", k->id, fabsf(need) * 57.2958f);
                }
            }
        }
    }
    bool blocked = false;
    if (push != 0) {
        float shut = -k->turned;   /* 0.1.9: a push may take it all the way back to the frame */
        float lo = k->swing > 0 ? shut : k->extraPhi, hi = k->swing > 0 ? k->extraPhi : shut;
        float step = 5.0f * dt; float pp = push > step ? step : push < -step ? -step : push;   /* 0.1.11: swept, at most 5 rad/s (a push could snap it 20 degrees in a tick) */
        float np = k->phi + pp; np = np < lo ? lo : np > hi ? hi : np;
        float rate = (np - k->phi) / dt; rate = rate > 4.0f ? 4.0f : rate < -4.0f ? -4.0f : rate;
        if (np != k->phi) { k->phi = np; if (fabsf(rate * 0.6f) > fabsf(k->phiV) || rate * k->phiV < 0) k->phiV = rate * 0.6f; k->state = 1; k->pushed = true; }
        else blocked = true;   /* against the wall or the frame: it can't give */
    }
    /* someone held against it for a second while it can't give (wedged against the wall or the frame): it swings open
     * to the wall. 0.1.9: only while blocked, so walking a door shut isn't undone halfway */
    k->contact = touching && blocked ? k->contact + dt : 0;
    if (k->contact > 1.0f) { k->phiV = k->swing * 2.5f; k->state = 1; k->contact = 0; }
    /* 0.3.0: an Open order on a loose door: swung by the trooper to the dial's angle (or the wall), at 2.5 rad/s */
    if (k->goalOn) {
        float dd = k->goalPhi - k->phi, step = 2.5f * dt;
        if (fabsf(dd) <= step) { k->phi = k->goalPhi; k->goalOn = false; } else k->phi += dd > 0 ? step : -step;
        k->phiV = 0; k->state = k->goalOn ? 1 : 2; k->restLogged = !k->goalOn;
    }
    /* free on its hinge: friction and a little air, the wall on one side and the frame on the other */
    if (k->state == 1 && !k->goalOn) {
        float sp = fabsf(k->phiV), dec = (k->fric + 0.4f * sp) * dt;
        bool eased = false;
        if (k->easeOn) {
            /* 0.3.13: eased exactly onto the angle: the slowing is worked out afresh each tick from the distance left, and a
             * step that would pass the angle stops on it at the speed meant to be left there (0.3.10 slowed it at a fixed
             * rate per tick: a fast door went past in one step with most of its speed and swung wide open) */
            float rem = -k->phi * k->swing;
            if (rem <= 0.0005f || sp <= k->vEnd) k->easeOn = false;
            else {
                float a = (sp * sp - k->vEnd * k->vEnd) / (2.0f * rem);
                float vn = sp - a * dt; if (vn < k->vEnd) vn = k->vEnd;
                float move = 0.5f * (sp + vn) * dt;
                if (move >= rem) { k->phi = 0; vn = k->vEnd; k->easeOn = false; } else k->phi += k->swing * move;
                k->phiV = k->swing * vn; eased = true;
            }
        }
        if (!eased) {
            k->phi += k->phiV * dt;
            k->phiV = sp <= dec ? 0.0f : k->phiV * ((sp - dec) / sp);
        }
        if ((k->phi - k->extraPhi) * k->swing > 0) {   /* back against the wall */
            bool first = k->firstHit; float eb = first ? k->e : k->eWall; k->firstHit = false;   /* 0.3.7: the kick's own bounce off the wall the first time */
            k->phi = k->extraPhi; k->phiV = -k->phiV * eb; if (fabsf(k->phiV) > 6.0f) k->phiV = k->phiV > 0 ? 6.0f : -6.0f;
            if (fabsf(k->phiV) < (first ? 0.04f : 0.3f)) k->phiV = 0;   /* 0.3.11: the eased kick's soft knock still swings it back a little */
        }
        float limitAt = k->pushed ? -k->turned : k->closeAt;   /* its own drift stops at 45 %, a pushed door at the frame */
        if ((k->phi - limitAt) * k->swing < 0) {   /* swung back to the frame */
            k->phi = limitAt; k->phiV = -k->phiV * 0.3f; if (fabsf(k->phiV) < 0.3f) k->phiV = 0;
        }
        if (k->phiV == 0) {
            k->state = 2;   /* at rest, still on its hinges: pushed again by whoever walks into it */
            if (!k->restLogged) { k->restLogged = true; static int logs; if (logs++ < 6) LOGV("%s door %u came to rest %.0f degrees off where it opened to", k->hand ? "opened" : k->blast ? "blasted" : "kicked", k->id, fabsf(k->phi) * 57.2958f); }
        }
    }
    if (k->phi != phi0 || !k->wrote) {
        kick_write(k); k->wrote = true; k->wroteAngle = F<float>(s, o_curAngle);
        if (push != 0) { static int logs; if (logs++ < 6) LOGV("%s door %u pushed by someone walking into it (%.0f degrees to clear them)", k->hand ? "opened" : k->blast ? "blasted" : "kicked", k->id, fabsf(push) * 57.2958f); }
    }
    /* 0.1.9: pushed back (nearly) shut: handed to the game as a closing door, the way Door_Server::Close starts one
     * (from the angle it is at to the closed angle, over a short swing, DOOR_STATE_CLOSING). Its own update shuts it
     * and makes it DOOR_STATE_CLOSED: an ordinary door again, to be opened, kicked or breached */
    float ang = F<float>(s, o_curAngle);
    if (k->pushed && fabsf(ang - k->angle0) < 6.0f && o_doorState >= 0 && o_startAngle >= 0) {
        F<float>(s, o_startAngle) = ang; F<float>(s, o_tgtAngle) = k->angle0;
        if (o_doorTime >= 0) F<int32_t>(s, o_doorTime) = 120;
        F<int32_t>(s, o_doorTimer) = 120;
        F<int32_t>(s, o_doorState) = (int32_t)g_stateClosing;
        static int logs; if (logs++ < 6) LOGV("%s door %u pushed shut: a normal closed door again%s", k->hand ? "opened" : k->blast ? "blasted" : "kicked", k->id, o_canClose >= 0 && !F<bool>(s, o_canClose) ? " (the game had it as not closable)" : "");
        close_sound(s, k->id);
        k->s = NULL;
    } else if (k->state == 2 && o_doorState >= 0 && fabsf(ang) < 15.0f && g_updPathData) {
        /* 0.5.11 (the user: "I just had an AI completely run through a door", which looked shut): a loose door that
         * came to rest nearly shut (a hard kick's rebound, a push, a swing to a small angle) was still DOOR_STATE_OPEN,
         * which the game paths straight through. It is shut where it stands now (ajar, as it looks): nothing walks
         * through it, and it is opened (from that angle), kicked or breached like any closed door */
        F<int32_t>(s, o_doorState) = (int32_t)g_stateClosed; F<int32_t>(s, o_doorTimer) = 0; F<float>(s, o_tgtAngle) = ang;
        opfx_fov_acquire(); g_updPathData(s, 0); g_updPathData(s, 1); opfx_fov_release();
        static int logs; if (logs++ < 6) LOGV("%s door %u came to rest %.0f degrees ajar: shut there (a closed door again)", k->hand ? "opened" : k->blast ? "blasted" : "kicked", k->id, fabsf(ang));
        k->s = NULL;
    }
}

/* ---------------- 0.3.0: Open to an angle, and Open on a loose door (the user, 2026-12-13) ----------------
 * An Open order on a door gets the spy camera's dial (the GUI's "#waypoint_camera_slider", the one the game puts on
 * ACTION_SPY_CAMERA and ACTION_MOUNT_WEAPON waypoints): turning it sets how far the door opens, from shut to fully open on
 * the side the trooper pushes it to. The knob points the way the door's free edge will point. Untouched, it is fully open,
 * the game's own. The angle goes to the server in the order itself (sActionWP::v2.x, ANGLE_MARK + the game angle in
 * degrees: v2.x is sent with the order and nothing of the game's reads it for an Open), and Door_Server::Open's target
 * and swing time are cut to it.
 * 0.3.1 (the user: the trooper opened the door at once, "It should come up with the UI after you press the button"): an
 * order with a dial waits at the door until the dial is let go of (Slider::OnCursorUp: a click on the knob will do), which
 * sends ANGLE_CONFIRMED + the angle. ActionDoorOpen is the order's per-tick step (ActionWP_Server::DoAction calls it
 * until it answers true), so answering false holds the trooper there.
 * 0.3.3 (the user: "We should have a confirm button under the dial"): a button under the dial confirms it, the game's
 * own "#suppression_stop" cloned like the dial, its pictures swapped for the open-door path icon; its click is caught in
 * GUI::Item::ExecuteOnEvent (and not passed on: the clone still carries Stop Suppression's TriggerEvent). Letting go of
 * the dial no longer confirms, unless the button can't be made.
 * A door hanging loose on its hinges (kicked, or opened and drifted back) is open to the game, so it never offers Open
 * and Door_Server::Open ignores one. Here its default order is Open while it stands off the wall (unless it is more than
 * half open and the game offers Close), and ActionWP_Server::ActionDoorOpen swings it to the dial's angle, or to the wall.
 * Host/single player: the dial reads the server's copy of the door, which only the host has. */
static bool g_openDial = true, g_openLoose = true, g_dialWaits;   /* g_dialWaits: 0.3.1, the let-go hook is in */
static int64_t g_actOpen = 21, g_actClose = 22, g_actKick = 20;
#define ANGLE_MARK 10000.0f
#define ANGLE_CONFIRMED 20000.0f   /* 0.3.1: let go of: the trooper may open it */
static int32_t o_wpAction = -1, o_wpSlider = -1, o_swAction = -1, o_actType = -1, o_actTarget = -1, o_actDir = -1, o_actV2 = -1,
               o_actOrigin = -1, o_actGocode = -1, o_tplOpenAngle = -1, o_tplOpenTime = -1, o_doorOpenAngle = -1, o_guiRoot = -1,
               o_itemAcceptInput = -1, o_clientId = -1;
typedef void* (*FindChildFn)(void* item, const char* name);
typedef void (*AddChildFn)(void* parent, void* child);
typedef void (*SetUserDataFn)(void* item, const void* ud, bool b);
typedef void (*ItemFn)(void* item);
typedef void (*SliderSetFn)(void* sl, float v);
typedef float (*SliderGetFn)(const void* sl);
typedef bool (*WpBoolFn)(const void* wp);
typedef void (*WpFn)(void* wp);
static FindChildFn g_findChild; static AddChildFn g_addChild; static SetUserDataFn g_setUserData; static ItemFn g_itemShow;
static int32_t o_slStart = -1, o_slEnd = -1; static SliderSetFn g_sliderSet; static SliderGetFn g_sliderGet;
typedef void (*WpVisFn)(void*); static WpVisFn g_wpRemoveVis, g_wpUpdateVis;   /* 0.5.16 */
typedef bool (*GuiBoolFn)(void*); static GuiBoolFn g_anyMenu; static void** g_rendererP;   /* 0.5.15 */
static WpBoolFn g_wpCanCtrl; static WpFn g_wpSend; static void** g_guiMgr; static void** g_wpPotential;
/* 0.3.3: the confirm button */
typedef void (*BtnTexFn)(void* btn, int state, uint32_t tex);
typedef uint32_t (*TexLoadFn)(void* mgr, const char* path, bool b);
typedef void (*DeleteItemFn)(void* mgr, void* item);
typedef void (*SetOriginFn)(void* item, uint64_t v2);   /* Vector2 by value: two floats in one register */
typedef void (*SetVisibleFn)(void* item, bool v);
static BtnTexFn g_btnTex; static TexLoadFn g_texLoad; static DeleteItemFn g_deleteItem; static SetOriginFn g_setOrigin; static SetVisibleFn g_setVisible;
static void** g_texMgrP; static uint32_t g_confirmTex; static bool g_buttonOk;
static int32_t o_itemOrigin = -1, o_itemHidden = -1;
static int32_t o_btnRO = -1, o_roScale = -1, o_roUpdate = -1, o_itemSize = -1; static uint32_t sz_ro;
#define CONFIRM_SCALE 1.4f   /* 0.3.4: the user, "make the button a little bigger" */

/* the door's pose at a game angle as axes: GetNormalDoorTf's matrix, rows or columns as the game's own pose shows */
/* 0.3.2: columns, for certain: Entity_Common::SetTransformRaw copies the Matrix3's columns into m_left, m_up and
 * m_forward. 0.3.1 guessed when no door had been seen open, and its guess (the way that takes the door away from the
 * trooper) could be the mirror image: the dial ran the wrong way round (the user, 2026-12-13) */
static int g_poseCols = 1;
static void m3_axes(const float* m3, V3 R[3], bool cols)
{
    for (int k = 0; k < 3; k++) R[k] = cols ? v3(m3[k], m3[3 + k], m3[6 + k]) : v3(m3[3 * k], m3[3 * k + 1], m3[3 * k + 2]);
}
static bool pose_axes_as(void* s, float ang, V3* o, V3 R[3], bool cols)
{
    alignas(16) float m3[16];
    if (!door_pose_at(s, ang, o, m3)) return false;
    m3_axes(m3, R, cols); return true;
}
/* 0.3.1: only a door standing open tells rows from columns (a shut door's pose is the same either way: 0.3.0 chose
 * blind); until one has, the dial picks the way that swings the door away from the trooper */
static void pose_learn(void* s)
{
    if (g_poseCols >= 0) return;
    float cur = F<float>(s, o_curAngle); if (fabsf(cur) < 10.0f) return;
    V3 co, ca[3]; pose_of(s, &co, ca); V3 o2, A[3], B[3];
    if (!pose_axes_as(s, cur, &o2, A, true) || !pose_axes_as(s, cur, &o2, B, false)) return;
    float ea = 0, eb = 0; for (int k = 0; k < 3; k++) { ea += len(A[k] - ca[k]); eb += len(B[k] - ca[k]); }
    if (fabsf(ea - eb) < 0.05f) return;
    g_poseCols = ea <= eb ? 1 : 0;
    LOGV("open dial: the door pose's axes are its %s (door %u at %.0f degrees: off by %.3f, the other way %.3f)", g_poseCols ? "columns" : "rows", F<uint32_t>(s, o_id), cur, g_poseCols ? ea : eb, g_poseCols ? eb : ea);
}
static bool g_dialCols = true;   /* the convention the dial in use goes by */
static bool pose_axes(void* s, float ang, V3* o, V3 R[3]) { return pose_axes_as(s, ang, o, R, g_poseCols >= 0 ? g_poseCols == 1 : g_dialCols); }
typedef void* (*MapToGuiFn)(const void* gui, float* out2, const float* p3);
static MapToGuiFn g_mapToGui; static void** g_gameGuiP;   /* 0.5.9: GameGUI::ConvertMapToGUICoords, g_pGameGUI */
struct Dial {
    uint32_t wp, door; DWORD used;
    void* wpPtr;           /* 0.5.17: the waypoint it was set up on */
    float full;            /* the game angle fully open, signed the way it opens */
    V3 cl, he; int wa;     /* the door's box and its width axis */
    V3 hinge;              /* the hinge edge (level) */
    V3 mid;                /* 0.5.11: the shut door's middle: where the dial sits */
    V3 freeEnd, openPt;    /* 0.5.12: the shut door's latch end; a point out on the side it opens into */
    float aFree, sgn, frac, lastSet, sentFrac; bool hasSet;
    V3 from;               /* 0.5.14: where the trooper opens it from, as set up */   /* 0.5.12: the arch on screen this frame; the share of the swing chosen */
    float value; bool hasValue, made;
    float want; bool gliding; LONGLONG glideT; /* 0.6.5: the share the cursor asks for; the knob glides there */
    void* slider; bool letGo, sentConfirmed;   /* 0.3.1 */
    void* button;                              /* 0.3.3: the confirm button under the dial */
};
static Dial g_dials[16];

static Dial* dial_for(uint32_t wp)
{
    Dial* free_ = NULL; Dial* old = &g_dials[0];
    for (auto& d : g_dials) { if (d.wp == wp) return &d; if (!d.wp && !free_) free_ = &d; if (d.used < old->used) old = &d; }
    Dial* d = free_ ? free_ : old; memset(d, 0, sizeof *d); d->wp = wp; return d;
}
static float yaw_deg(V3 d) { return atan2f(-d.z, d.x) * 57.2958f; }   /* the dial's own way of turning a direction into degrees */
static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
static bool door_centre(const Dial* dl, void* s, float ang, V3* c)
{
    V3 o, R[3]; if (!pose_axes(s, ang, &o, R)) return false;
    *c = o + rot(R, dl->cl); return true;
}
/* where the free edge points at a game angle: from the hinge to the door's middle, level */
static bool free_dir(const Dial* dl, void* s, float ang, V3* d)
{
    V3 c; if (!door_centre(dl, s, ang, &c)) return false;
    V3 v = c - dl->hinge; v.y = 0; *d = norm(v, v3(1, 0, 0)); return true;
}
static bool dial_setup(Dial* dl, void* s, V3 from, bool loose)
{
    unsigned char* tpl = o_tplS >= 0 ? F<unsigned char*>(s, o_tplS) : NULL;
    float open = tpl && o_tplOpenAngle >= 0 ? *(float*)(tpl + o_tplOpenAngle) : 90.0f;
    if (!(open > 5.0f && open < 200.0f)) open = 90.0f;
    float sign;
    if (loose) sign = F<float>(s, o_curAngle) >= 0 ? 1.0f : -1.0f;
    else {   /* the side Door_Server::Open picks: the opener against the door's initial forward (m_initialOrientation 2, 5, 8) */
        const float* R0 = (const float*)((unsigned char*)s + o_initOri); V3 o = F<V3>(s, o_origin);
        float sd = (from.x - o.x) * R0[2] + (from.y - o.y) * R0[5] + (from.z - o.z) * R0[8];
        sign = sd <= 0 ? -1.0f : 1.0f;
    }
    dl->full = sign * open;
    float sc = F<float>(s, o_scale); if (!(sc > 0.05f && sc < 20.0f)) sc = 1.0f;
    door_box(s, sc, &dl->cl, &dl->he);
    pose_learn(s);
    if (g_poseCols < 0 && !loose) {   /* not known yet: the way that takes the door away from the trooper */
        V3 oa, Ra[3], ob, Rb[3], o0, R0c[3];
        if (pose_axes_as(s, 0.0f, &o0, R0c, true) && pose_axes_as(s, dl->full, &oa, Ra, true) && pose_axes_as(s, dl->full, &ob, Rb, false)) {
            V3 c0 = o0 + rot(R0c, dl->cl), ca = oa + rot(Ra, dl->cl), cb = ob + rot(Rb, dl->cl), side = from - c0; side.y = 0;
            g_dialCols = dot(ca - c0, side) <= dot(cb - c0, side);
        }
    }
    V3 o0, R0[3], o1, R1[3];
    if (!pose_axes(s, 0.0f, &o0, R0) || !pose_axes(s, dl->full, &o1, R1)) return false;
    float hx[3] = { dl->he.x, dl->he.y, dl->he.z }; int thin = hx[0] <= hx[1] && hx[0] <= hx[2] ? 0 : hx[2] <= hx[1] ? 2 : 1;
    dl->wa = -1; float best = 2;
    for (int i = 0; i < 3; i++) if (i != thin && fabsf(R0[i].y) < best) { best = fabsf(R0[i].y); dl->wa = i; }
    if (dl->wa < 0) return false;
    float hw = dl->wa == 0 ? dl->he.x : dl->wa == 1 ? dl->he.y : dl->he.z;
    V3 c0 = o0 + rot(R0, dl->cl), c1 = o1 + rot(R1, dl->cl);
    V3 a0 = c0 - R0[dl->wa] * hw, b0 = c0 + R0[dl->wa] * hw, a1 = c1 - R1[dl->wa] * hw, b1 = c1 + R1[dl->wa] * hw;
    bool hingeA = len(a1 - a0) <= len(b1 - b0);
    dl->hinge = hingeA ? a0 : b0; dl->mid = c0; dl->freeEnd = hingeA ? b0 : a0;
    {   /* 0.5.14 (the user: "it needs to react to what side the operator is on"): the arch on the far side from the
         * trooper, where the door swings (it opens away from its opener); by the swing only if he's on the door's line */
        V3 line = norm(b0 - a0, v3(1, 0, 0)), dc = c1 - c0, fs = from - c0;
        dc = dc - line * dot(dc, line); dc.y = 0; fs = fs - line * dot(fs, line); fs.y = 0;
        V3 away = !loose && len(fs) > 0.05f ? fs * -1.0f : dc;
        dl->openPt = c0 + norm(away, v3(0, 0, 1)) * 0.5f; dl->from = from;
    }
    return true;
}
/* 0.5.12 (the user, of 0.5.11's arch: "The UI moves with the camera. it should be locked like this", and "its reversed,
 * pushing the arrow all the way to the left makes it open only a little"): the arch is on the door: from the shut
 * door's latch end (shut) round through the side it opens into to its hinge end (fully open), worked out on screen
 * each frame from where those points are drawn (ConvertMapToGUICoords), so it turns with the camera. The dial's angles
 * are screen angles (0 right, 90 up). What's chosen is kept as a share of the swing, not a dial angle. */
#define DIAL_IN 10.0f
#define DIAL_SPAN 160.0f
/* 0.5.13 (the user, of 0.5.12: "Now its the wrong way around. Please lock in"): the arch bowed toward the trooper, its
 * ends right: ConvertMapToGUICoords' y runs up the screen, not down, so the bow's side came out mirrored */
static float scr_ang(const float m[2], const float p[2]) { return atan2f(p[1] - m[1], p[0] - m[0]) * 57.2958f; }
static bool dial_screen(Dial* dl)
{
    if (!g_mapToGui || !g_gameGuiP || !*g_gameGuiP) return false;
    float pm[3] = { dl->mid.x, 1.0f, dl->mid.z }, pf[3] = { dl->freeEnd.x, 1.0f, dl->freeEnd.z }, po[3] = { dl->openPt.x, 1.0f, dl->openPt.z };
    alignas(8) float m[2], f[2], o[2];
    g_mapToGui(*g_gameGuiP, m, pm); g_mapToGui(*g_gameGuiP, f, pf); g_mapToGui(*g_gameGuiP, o, po);
    dl->aFree = scr_ang(m, f); dl->sgn = wrap180(scr_ang(m, o) - dl->aFree) >= 0 ? 1.0f : -1.0f;
    return true;
}
static float wrap360(float a) { while (a < 0) a += 360.0f; while (a >= 360.0f) a -= 360.0f; return a; }
#define DIAL_MIN_FRAC 0.12f   /* 0.3.5: never less than this much open (at 0 the door stayed shut, "open", and was walked through) */
/* 0.6.5 (the user: "it jumps a lot when moved to the right handside"): the arch runs from the least open to fully open.
 * Its shut end was 0, so over its last 19 degrees the cursor pulled the knob on and the minimum pushed it back, each frame */
static float dial_value_of(const Dial* dl, void* s, float ang)
{
    (void)s; float f = fabsf(dl->full) > 1.0f ? ang / dl->full : 1.0f;
    f = (f - DIAL_MIN_FRAC) / (1.0f - DIAL_MIN_FRAC); f = f < 0 ? 0 : f > 1 ? 1 : f;
    return wrap360(dl->aFree + dl->sgn * (DIAL_IN + DIAL_SPAN * f));
}
static float dial_frac_of(const Dial* dl, float value)
{
    float d = wrap180(value - dl->aFree) * dl->sgn;   /* round from the shut end, on the arch's side */
    float f = (d - DIAL_IN) / DIAL_SPAN; f = f < 0 ? 0 : f > 1 ? 1 : f; return DIAL_MIN_FRAC + (1.0f - DIAL_MIN_FRAC) * f;
}
/* 0.6.5: one of our dials dragged, in place of Slider::OnCursorMove(slider, cursor), which moves the knob in whole
 * degrees, flips it to the other end once the cursor is round the back of the arch, and fires the spy camera's event.
 * Here the knob holds the end it is at while the cursor is off the arch, and glides (dial_glide) to where it points */
static int32_t o_slBtn = -1, o_btnFocus = -1, o_itemGlobal = -1; static bool g_dialDrag;
static int slider_move_pre(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* sl = (unsigned char*)r->rcx; if (!sl) return DK2ML_CALL_ORIGINAL;
    for (auto& d : g_dials) if (d.wp && d.made && d.slider == sl) {
        unsigned char* b = F<unsigned char*>(sl, o_slBtn);
        if (!b || !F<bool>(b, o_btnFocus) || !F<bool>(sl, o_itemAcceptInput)) return DK2ML_CALL_ORIGINAL;   /* not held: the game's own does nothing */
        float c[2]; uint64_t packed = r->rdx; memcpy(c, &packed, 8);
        const float* o = &F<float>(sl, o_itemGlobal); float x = c[0] - o[0], y = c[1] - o[1];
        if (x * x + y * y < 20.0f * 20.0f) return DK2ML_SKIP_ORIGINAL;   /* on the dial's middle a pixel is a wild turn */
        float turn = wrap180(atan2f(y, x) * 57.2958f - d.aFree) * d.sgn, at = d.gliding ? d.want : d.frac;
        if (turn < DIAL_IN || turn > DIAL_IN + DIAL_SPAN) d.want = at > (1.0f + DIAL_MIN_FRAC) * 0.5f ? 1.0f : DIAL_MIN_FRAC;
        else d.want = dial_frac_of(&d, d.aFree + d.sgn * turn);
        if (!d.gliding) { d.gliding = true; d.glideT = 0; }
        return DK2ML_SKIP_ORIGINAL;
    }
    return DK2ML_CALL_ORIGINAL;
}
static void dial_glide(Dial* d)
{
    if (!d->gliding) return;
    LARGE_INTEGER q, f; QueryPerformanceCounter(&q); QueryPerformanceFrequency(&f);
    float dt = d->glideT ? (float)((double)(q.QuadPart - d->glideT) / (double)f.QuadPart) : 0.016f; d->glideT = q.QuadPart;
    float left = d->want - d->frac; d->frac += left * (1.0f - expf(-dt / 0.035f));
    if (d->letGo || fabsf(d->want - d->frac) < 0.002f) { d->frac = d->want; d->gliding = false; }
}
static float dial_angle_of(const Dial* dl, void* s, float value) { (void)s; return dl->full * dial_frac_of(dl, value); }
/* 0.6.4 (the user: "door dial seemed to have moved"): what Slider::SetRange did, as game version 115 has it inside
 * ActionWP_Client::UpdateVisuals for the spy camera: the range, its start put below its end where it crosses 0/360, and
 * the arch's picture turned to the range's middle. 0.6.3 only wrote the range, so the arch stayed on the right */
static int32_t o_slBack = -1, o_imgRO = -1, o_roFlags = -1, o_roFwd = -1, o_roRight = -1;
static void slider_range(void* sl, float* lo, float* hi)
{
    if (*lo > *hi) *lo -= 360.0f;
    F<float>(sl, o_slStart) = *lo; F<float>(sl, o_slEnd) = *hi;
    unsigned char* im = F<unsigned char*>(sl, o_slBack); if (!im) return;
    unsigned char* ro = im + o_imgRO; float a = (*lo + *hi) * 0.5f / 57.2958f, c = cosf(a), s = sinf(a); uint32_t fl = F<uint32_t>(ro, o_roFlags);
    F<bool>(ro, o_roUpdate) = true;
    if (!(fl & 8)) F<V3>(ro, o_roFwd) = v3(c, s, 0);
    if (!(fl & 4)) F<V3>(ro, o_roRight) = v3(s, -c, 0);
}
/* the arch's range and the knob, from the share chosen, as the camera now shows the door */
static void dial_lay(Dial* dl, void* sl)
{
    float y0 = dial_value_of(dl, NULL, 0.0f), y1 = dial_value_of(dl, NULL, dl->full);
    y1 = y0 + wrap180(y1 - y0);
    float lo = y0 < y1 ? y0 : y1, hi = y0 < y1 ? y1 : y0;
    if (lo < 0) lo += 360.0f; if (hi < 0) hi += 360.0f;   /* as the game sets the spy camera's */
    slider_range(sl, &lo, &hi);
    float nv = dial_value_of(dl, NULL, dl->full * dl->frac);
    /* 0.5.14 (the user: "depending on the camera angle, i cannot move the arrow"): Slider::SetValue clamps to
     * [start, end] as plain numbers, so where the arch crossed 0/360 on screen the knob was put back at one end every
     * frame. The value is put in the range's own numbers */
    while (nv < lo - 0.01f) nv += 360.0f; while (nv > hi + 0.01f) nv -= 360.0f;
    g_sliderSet(sl, nv); dl->lastSet = nv; dl->hasSet = true;
}
static bool door_is_loose(void* s, uint32_t id) { Kick* k = kick_find(s, id); return k && k->state >= 1; }

/* ActionWP_Client::Update: the dial on Open orders on doors */
/* 0.6.0 (the user: "Could we make the door open icon right clickable" ... "Show the dial"): a left-clicked Open is the
 * game's own (the door opens all the way, no dial); a right-clicked one gets the dial. The ring menu's buttons react to
 * a left click only: GUI::Button::OnCursorDown(button, pos, mouse button) arms a click on a left press (1); a right one
 * (2) fires EVENT_RCLICK_DOWN, which they ignore. A right press on a ring-menu button (one whose click carries the
 * waypoint menu's event, 0x51, as FindWaypointMenuButton looks for) now fires its click too, marked as a right-click;
 * if that click makes an Open order (ActionWP_Client::OnChangeAction), its door is noted, and the Open order on that
 * door seen within 3 s (the one the menu made: a ghost's order comes back from the server as a new waypoint) gets the
 * dial. Right-clicking any other ring-menu button does what a left click does. */
typedef void (*ExecEventFn)(void* item, int type, uint64_t pos);
static ExecEventFn g_execEvent; static int g_rcEvClick = 2; static bool g_rightClick; static uint32_t g_rcDoor; static DWORD g_rcTick;
static struct { uint32_t id; void* p; } g_dialWanted[32]; static int g_dwNext;
static bool dial_wanted(unsigned char* wp, uint32_t wid, uint32_t door)
{
    for (auto& x : g_dialWanted) if (x.id == wid && x.p == wp) return true;
    if (g_rcDoor && g_rcDoor == door && GetTickCount() - g_rcTick < 3000) {
        g_dialWanted[g_dwNext].id = wid; g_dialWanted[g_dwNext].p = wp; g_dwNext = (g_dwNext + 1) & 31; g_rcDoor = 0;
        LOGV("open dial: order %u on door %u was right-clicked: dial", wid, door);
        return true;
    }
    return false;
}
static void dial_unwant(void* wp) { for (auto& x : g_dialWanted) if (x.p == wp) { x.id = 0; x.p = NULL; } }
static bool ring_button(unsigned char* it)
{
    if (!it || it[0x80] || !it[0x90]) return false;   /* m_hidden, m_bAcceptInput */
    void** acts = *(void***)(it + 0x110); int n = *(int*)(it + 0x118);   /* m_eventProperties[EVENT_CLICK]'s actions */
    if (!acts || n <= 0 || n > 16) return false;
    for (int i = 0; i < n; i++) if (acts[i] && *(int*)((unsigned char*)acts[i] + 0x28) == 0x51) return true;   /* sAction::eventId */
    return false;
}
static int button_down_pre(DK2ML_Regs* r, void* u)
{
    (void)u;
    if ((int)(uint32_t)r->r8 != 2 || !g_openDial || !g_execEvent || !ring_button((unsigned char*)r->rcx)) return DK2ML_CALL_ORIGINAL;
    static int logs; if (logs++ < 10) LOGV("ring menu: a button right-clicked: its click, marked as a right-click");
    g_rightClick = true; g_execEvent((void*)r->rcx, g_rcEvClick, r->rdx); g_rightClick = false;
    return DK2ML_SKIP_ORIGINAL;
}
static int change_action_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; r->scratch[1] = (uint64_t)(uint32_t)r->rdx; return DK2ML_CALL_ORIGINAL; }
static void change_action_post(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* wp = (unsigned char*)r->scratch[0];
    if (!wp || (int32_t)r->scratch[1] != (int32_t)g_actOpen || o_wpAction < 0) return;
    uint32_t door = *(uint32_t*)(wp + o_wpAction + o_actTarget);
    if (g_rightClick) {
        g_rcDoor = door; g_rcTick = GetTickCount();
        /* 0.6.2 (the user: "The confirm icon is not redrawn after going back to it after confirming"): right-clicking Open
         * again on an order whose dial was confirmed brought the dial back still confirmed, so its button stayed hidden.
         * A new right-click opens the choice again: the button shows, the trooper waits for it, the angle set is kept */
        for (auto& d : g_dials) if (d.wp && d.wpPtr == wp && d.letGo) {
            d.letGo = false; d.sentConfirmed = false; d.sentFrac = -1.0f;
            LOGV("open dial: order %u right-clicked again: its dial is open to change and confirm again", d.wp);
        }
    }
    else { dial_unwant(wp); if (g_rcDoor == door) g_rcDoor = 0; }   /* a left-clicked Open: the game's own, even on an order that had the dial */
}
static int wp_update_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; return DK2ML_CALL_ORIGINAL; }
static void wp_update_post(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* wp = (unsigned char*)r->scratch[0];
    if (!g_openDial || !wp || !g_doorListS) return;
    unsigned char* act = wp + o_wpAction;
    /* 0.5.14 (the user: an Open ordered from afar shows its dial only once the trooper has walked up): why an order on a
     * door has no dial, logged once each time it changes, to find which check holds it back */
    int32_t aty = *(int32_t*)(act + o_actType);
    static unsigned char* dgWp[8]; static int dgWhy[8], dgLogs;
    auto why = [&](int w, const char* txt) {
        int k = -1; for (int i = 0; i < 8; i++) if (dgWp[i] == wp) { k = i; break; }
        if (k < 0) { static int rr; k = rr++ & 7; dgWp[k] = wp; dgWhy[k] = -1; }
        if (dgWhy[k] != w) { dgWhy[k] = w; if (dgLogs++ < 60) api->Log("open dial: order %u (action %d, door %u): %s", F<uint32_t>(wp, o_id), aty, *(uint32_t*)(act + o_actTarget), txt); }
    };
    /* 0.5.16 (the user: "Using the spy cam and then transitioning to opening the door bugsout the UI"): changing a
     * waypoint's action doesn't always rebuild its visuals (OnChangeAction calls RemoveVisuals and UpdateVisuals only on
     * some paths), so the Open dial took over the spy camera's slider without being set up, or the spy camera kept the
     * dial. A slider that doesn't fit the action is cleared the game's way, RemoveVisuals then UpdateVisuals */
    {
        void* cur = F<void*>(wp, o_wpSlider); bool ours = false;
        if (cur) for (auto& d : g_dials) if (d.slider == cur) { ours = true; break; }
        bool isOpen = aty == (int32_t)g_actOpen;
        if (cur && g_wpRemoveVis && g_wpUpdateVis && (isOpen ? !ours : ours)) {
            g_wpRemoveVis(wp); g_wpUpdateVis(wp);
            static int logs; if (logs++ < 6) api->Log("open dial: order %u changed to %s: its slider made again", F<uint32_t>(wp, o_id), isOpen ? "Open" : "another action");
            if (!isOpen) return;
            if (F<void*>(wp, o_wpSlider)) return;   /* the game made one again: next frame */
        }
    }
    if (aty != (int32_t)g_actOpen) { if (aty >= 20 && aty <= 22) why(1, "not an Open action"); return; }
    if (g_wpPotential && *g_wpPotential == wp) { why(2, "the ghost under the cursor"); return; }
    uint32_t doorId = *(uint32_t*)(act + o_actTarget);
    unsigned char* s = find_by_id(g_doorListS, doorId); if (!s) { why(3, "no such door"); return; }
    { Half* hf = half_find(doorId); if (hf && hf->failed) { why(4, "a failed breach"); return; } }   /* 0.5.7: a failed breach can't be opened */
    /* 0.5.19 (the user: "He shouldn't even open the dial though, we do physics based doors for a reason, he should just
     * push it open with his body/hand"): a door swinging loose (blasted, kicked, pushed ajar) has no dial: an Open order
     * on it is the trooper pushing it open by hand as he goes. A dial made while it was shut is taken away */
    if (door_is_loose(s, doorId)) {
        void* cur = F<void*>(wp, o_wpSlider); bool ours = false;
        if (cur) for (auto& d : g_dials) if (d.slider == cur) { ours = true; break; }
        if (ours && g_wpRemoveVis && g_wpUpdateVis) { g_wpRemoveVis(wp); g_wpUpdateVis(wp); }
        why(7, "a loose door: pushed open by hand, no dial"); return;
    }
    uint32_t wid = F<uint32_t>(wp, o_id);
    if (g_execEvent && !dial_wanted(wp, wid, doorId)) {   /* 0.6.0: only a right-clicked Open has the dial */
        void* cur = F<void*>(wp, o_wpSlider); bool ours = false;
        if (cur) for (auto& d : g_dials) if (d.slider == cur) { ours = true; break; }
        if (ours && g_wpRemoveVis && g_wpUpdateVis) { g_wpRemoveVis(wp); g_wpUpdateVis(wp); }
        /* 0.6.1 (the user: right-clicked, set and confirmed an angle, then changed to a plain Open: "he opens the door to
         * the previously confirmed angle"): the angle stays in the order (v2.x) and in the door's wanted angle. Both go,
         * and the server is told, so the plain Open swings the door all the way */
        float mark = *(float*)(act + o_actV2);
        if (fabsf(mark - ANGLE_MARK) < 1000.0f || fabsf(mark - ANGLE_CONFIRMED) < 1000.0f) {
            *(float*)(act + o_actV2) = 0.0f; g_wpSend(wp);
            for (auto& x : g_want) if (x.id == doorId) x.id = 0;
            for (auto& d : g_dials) if (d.wp == wid) d.hasValue = false;   /* a later right-click starts fully open again */
            LOGV("open dial: order %u on door %u is a plain Open now: the dial's angle dropped", wid, doorId);
        }
        why(8, "left-clicked (or made by a path): the game's own Open, no dial"); return;
    }
    why(F<void*>(wp, o_wpSlider) ? 6 : 5, F<void*>(wp, o_wpSlider) ? "the game has its own slider on it" : "dial shown");
    Dial* dl = dial_for(wid);
    /* 0.5.17 (the user, still: a spy camera order changed to Open shows a wrong-looking dial): a dial is kept by its
     * order's number, and numbers come round again (the next mission, a restart), and a waypoint that was a spy camera
     * order wasn't looked at while it was one. So a dial not updated in the last second, or on another waypoint, starts
     * afresh (its door, side, share and confirmed state were the old order's) */
    if (dl->wpPtr != wp || GetTickCount() - dl->used > 1000) {
        bool had = dl->made; void* oldSl = dl->slider; void* oldBtn = dl->button;
        if (oldBtn && oldSl && oldSl == F<void*>(wp, o_wpSlider) && g_guiMgr && *g_guiMgr) g_deleteItem(*g_guiMgr, oldBtn);   /* its button: ours to delete */
        memset(dl, 0, sizeof *dl); dl->wp = wid; dl->wpPtr = wp; dl->used = GetTickCount();
        static int logs; if (had && logs++ < 6) api->Log("open dial: order %u starts afresh (the dial kept for that number was another order's or stale)", wid);
        if (F<void*>(wp, o_wpSlider) && g_wpRemoveVis && g_wpUpdateVis) { g_wpRemoveVis(wp); g_wpUpdateVis(wp); if (F<void*>(wp, o_wpSlider)) return; }   /* a slider not set up for this dial: made again */
    }
    dl->used = GetTickCount();
    void* sl = F<void*>(wp, o_wpSlider);
    if (!sl) {
        if (!g_guiMgr || !*g_guiMgr) return;
        void* root = F<void*>(*g_guiMgr, o_guiRoot); if (!root) return;
        void* tplSl = g_findChild(root, "#waypoint_camera_slider"); if (!tplSl) { static int l; if (!l++) api->Log("open dial: #waypoint_camera_slider not found"); return; }
        if (!dl->made || dl->door != doorId) {
            V3 from = *(V3*)(act + o_actOrigin); if (len(from) < 0.01f) from = F<V3>(wp, o_origin);
            if (!dial_setup(dl, s, from, door_is_loose(s, doorId))) { static int l; if (l++ < 3) api->Log("open dial: door %u's pose not to hand", doorId); return; }
            dl->door = doorId; dl->made = true;
        }
        typedef void* (*CloneVFn)(void* self);
        void* sl2 = ((CloneVFn)(*(void***)tplSl)[1])(tplSl);   /* as ActionWP_Client::UpdateVisuals: the clone, under the root */
        if (!sl2) return;
        g_addChild(root, sl2);
        struct { void* p; uint32_t id; } ud = { NULL, wid }; g_setUserData(sl2, &ud, false);
        F<void*>(wp, o_wpSlider) = sl2;
        if (!dl->hasValue) { dl->frac = 1.0f; dl->hasValue = true; dl->sentFrac = -1.0f; }   /* fully open, to start */
        dl->hasSet = false; dial_screen(dl); dial_lay(dl, sl2);
        float lo = dial_value_of(dl, s, 0.0f), hi = dial_value_of(dl, s, dl->full);
        g_itemShow(sl2);
        dl->slider = sl2;
        dl->button = NULL;
        if (g_buttonOk) {   /* 0.3.3: the confirm button under it */
            void* tb = g_findChild(root, "#suppression_stop");
            if (tb) {
                void* b = ((CloneVFn)(*(void***)tb)[1])(tb);
                if (b) {
                    g_addChild(root, b);
                    /* 0.3.12: loaded for each button: a mission restart frees the game's textures and hands their ids out again,
                     * so a kept id showed some other picture (the user: "On mission restart the confirm icon on the UI changes") */
                    if (g_texMgrP && *g_texMgrP) g_confirmTex = g_texLoad(*g_texMgrP, "data/textures/gui_ingame/waypoints/door_open_path.dds", false);
                    if (g_confirmTex) for (int st = 0; st < 3; st++) g_btnTex(b, st, g_confirmTex);
                    if (o_btnRO >= 0 && o_roScale >= 0 && sz_ro >= 0x44 && sz_ro < 1024) {   /* 0.3.4: bigger, its pictures and where it takes clicks */
                        for (int st = 0; st < 3; st++) {
                            unsigned char* ro = (unsigned char*)b + o_btnRO + st * sz_ro;
                            float* sc = (float*)(ro + o_roScale); sc[0] *= CONFIRM_SCALE; sc[1] *= CONFIRM_SCALE;
                            if (o_roUpdate >= 0) ro[o_roUpdate] = 1;
                        }
                        if (o_itemSize >= 0) { int32_t* s2 = (int32_t*)((unsigned char*)b + o_itemSize); s2[0] = (int32_t)(s2[0] * CONFIRM_SCALE); s2[1] = (int32_t)(s2[1] * CONFIRM_SCALE); }
                    }
                    g_itemShow(b);
                    dl->button = b;
                }
            }
            if (!dl->button) { static int l; if (!l++) api->Log("open dial: no confirm button (#suppression_stop not found): letting go of the dial confirms"); }
        }
        if (o_itemAcceptInput >= 0) F<bool>(sl2, o_itemAcceptInput) = g_wpCanCtrl(wp);
        static int logs; if (logs++ < 4) LOGV("open dial on order %u for door %u: %.0f to %.0f degrees on the dial, fully open at game angle %.0f", wid, doorId, lo, hi, dl->full);
        { static int l2; if (l2++ < 12) api->Log("open dial: order %u's dial made (%p; takes input %d, waypoint flags 0x%X)", wid, sl2, ((unsigned char*)sl2)[0x90], F<uint32_t>(wp, 0x224)); }
        sl = sl2;
    }
    dl->slider = sl;
    /* 0.5.15 (the user: an Open ordered from afar "walks up to it THEN the UI shows up. The UI should show up and we
     * should be able to input our order"): ActionWP_Client::Update shows the waypoint's slider (vtable 0x48, a bool)
     * only while bit 1 of the waypoint's 0x224 flags is set (as it reads, once the trooper is there), with no menu
     * open and the renderer's GUI flag on. The Open dial is shown on those last two alone, from the moment it's ordered */
    {
        bool vis = true;
        if (g_anyMenu && g_gameGuiP && *g_gameGuiP && g_anyMenu(*g_gameGuiP)) vis = false;
        if (g_rendererP && *g_rendererP && !*((unsigned char*)*g_rendererP + 8)) vis = false;
        typedef void (*ItemVisFn)(void*, bool);
        ((ItemVisFn)(*(void***)sl)[9])(sl, vis);
    }
    /* 0.5.9 (the user: "make the door hinge UI always in the same position on the door, it moves depending on the
     * operators stance"): the game puts the dial on the waypoint (where the trooper stands) each update; here it goes
     * on the door's hinge instead, from the shut door's pose, the way the game does it (ConvertMapToGUICoords at 1 m
     * up, SetLocalOrigin). The confirm button follows below it. */
    if (g_mapToGui && g_setOrigin && g_gameGuiP && *g_gameGuiP && dl->made) {
        float p3[3] = { dl->mid.x, 1.0f, dl->mid.z }; alignas(8) float o2[2] = { 0, 0 };   /* 0.5.11: its middle, under the arch */
        g_mapToGui(*g_gameGuiP, o2, p3);
        uint64_t packed; memcpy(&packed, o2, 8); g_setOrigin(sl, packed);
        /* 0.5.18 (the user: "The drag hit box is disjonted from the arrow, and the door open UI is moved"): as
         * ActionWP_Client::Update does after SetLocalOrigin, the item's own update (vtable 0x10, 0): it works out where
         * the dial takes clicks from its origin. Without it the dial was drawn on the door but took clicks where the game
         * had put it, at the waypoint: a step off next to the door, far off for an order that had been a spy camera's */
        typedef void (*ItemUpdFn)(void*, int);
        ((ItemUpdFn)(*(void***)sl)[2])(sl, 0);
    }
    {   /* 0.5.14: the order's spot moved to the door's other side: set up again (the share chosen is kept) */
        V3 from = *(V3*)(act + o_actOrigin); if (len(from) < 0.01f) from = F<V3>(wp, o_origin);
        V3 df = from - dl->from; df.y = 0;
        if (dl->made && len(df) > 0.25f) dial_setup(dl, s, from, door_is_loose(s, doorId));
    }
    if (dial_screen(dl)) {   /* 0.5.12: the arch on the door as the camera shows it now; a drag since last frame is the share chosen */
        float v = g_sliderGet(sl);
        if (g_dialDrag) dial_glide(dl);
        else if (dl->hasSet && fabsf(wrap180(v - dl->lastSet)) > 0.3f) dl->frac = dial_frac_of(dl, v);
        dial_lay(dl, sl);
    }
    if (dl->button) {   /* 0.3.3: under the dial, shown with it, gone once confirmed */
        float* so = (float*)((unsigned char*)sl + o_itemOrigin);
        float bo[2] = { so[0], so[1] + 100.0f };
        uint64_t packed; memcpy(&packed, bo, 8); g_setOrigin(dl->button, packed);
        bool show = !F<bool>(sl, o_itemHidden) && !dl->letGo;
        g_setVisible(dl->button, show);
        static int logs; if (logs++ < 2) LOGV("open dial: confirm button at %.0f %.0f (dial at %.0f %.0f)", bo[0], bo[1], so[0], so[1]);
    }
    float fr = dl->frac < DIAL_MIN_FRAC ? DIAL_MIN_FRAC : dl->frac > 1 ? 1 : dl->frac;
    float mark = *(float*)(act + o_actV2);
    bool sent = fabsf(mark - ANGLE_MARK) < 1000.0f || fabsf(mark - ANGLE_CONFIRMED) < 1000.0f;
    bool confirmNow = dl->letGo && !dl->sentConfirmed;
    if (sent && !confirmNow && fabsf(fr - dl->sentFrac) < 0.003f) return;   /* sent, unchanged */
    dl->sentFrac = fr;
    float ang = dl->full * fr;
    V3 dir; if (!free_dir(dl, s, ang, &dir)) dir = v3(1, 0, 0);   /* the order's direction: where the free edge points */
    *(V3*)(act + o_actDir) = dir;
    if (dl->letGo) dl->sentConfirmed = true;
    *(float*)(act + o_actV2) = (dl->letGo ? ANGLE_CONFIRMED : ANGLE_MARK) + ang;
    g_wpSend(wp);
    if (confirmNow) {
        /* 0.3.7: the angle is kept for the door at once, so whichever Open comes first (the order's, or a door command on
         * the trooper's path) opens it to the dial's angle */
        Want* w = &g_want[0];
        for (auto& x : g_want) if (x.id == doorId || !x.id || GetTickCount() - x.tick > 15000) { w = &x; break; }
        w->id = doorId; w->ang = ang; w->tick = GetTickCount(); w->frac = 0;
        static int logs; if (logs++ < 6) LOGV("open dial: order %u let go of at game angle %.0f: the trooper opens the door", wid, ang);
    }
    static int logs; if (logs++ < 8) LOGV("open dial: order %u opens door %u to game angle %.0f (fully open %.0f)", wid, doorId, ang, dl->full);
}

static bool dial_holds(uint32_t door)
{
    if (!g_dialWaits || !g_openDial) return false;
    DWORD now = GetTickCount();
    for (auto& d : g_dials) if (d.wp && d.door == door && d.made && d.slider && !d.letGo && now - d.used < 1500) return true;
    return false;
}
/* 0.3.6: Human_Server::CmdQueueDoorOpen(human, door, kick): no door command while the door's Open dial is up. The
 * trooper's own door handling queued one on his way (Door_Server::Open, held since 0.3.2, kept the door shut, but the
 * command ran its opening animation: the user, "only play when actually opening the door") */
static int queue_open_pre(DK2ML_Regs* r, void* u)
{
    (void)u; void* door = (void*)r->rdx;
    if (door && !(r->r8 & 0xFF) && dial_holds(F<uint32_t>(door, o_id))) {
        static int logs; if (logs++ < 6) LOGV("door %u: no open command (and no opening animation) while its Open dial is up", F<uint32_t>(door, o_id));
        return DK2ML_SKIP_ORIGINAL;
    }
    return DK2ML_CALL_ORIGINAL;
}
/* 0.3.7: Human_Server::ProcessCmdDoorOpenClose(human, cmd): the door command itself, wherever it came from. The
 * trooper's path (AI::sGoto::UpdatePathOrStatus) queues one straight through CreateQueueCommand, not CmdQueueDoorOpen, so
 * 0.3.6's hook never saw it: it ran, played the opening animation, and the moment the dial was confirmed its Open went
 * through at full swing ahead of the order's (the user: "He opened the door instantly again and animation still played").
 * While the dial is up an open command on that door ends at once (answered done), so no animation. */
static int32_t o_cmdTarget = -1, o_cmdV1 = -1;
static int cmd_open_pre(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* cmd = (unsigned char*)r->rdx;
    if (!cmd || o_cmdTarget < 0 || o_cmdV1 < 0) return DK2ML_CALL_ORIGINAL;
    bool open = *(float*)(cmd + o_cmdV1) > 0.0f;   /* v1.x > 0: open (the game's own test), else close */
    uint32_t door = *(uint32_t*)(cmd + o_cmdTarget);
    /* 0.5.10: a failed breach isn't stopped here: this command carries kicks too (the user: "A kick does not work on a
     * half blown up door"); Door_Server::Open refuses its hand opens (open_pre) */
    if (open && dial_holds(door)) {
        static int logs; if (logs++ < 6) LOGV("door %u: an open command ended while its Open dial is up (no animation)", door);
        r->rax = 1; return DK2ML_SKIP_ORIGINAL;
    }
    return DK2ML_CALL_ORIGINAL;
}
/* 0.3.1: Slider::OnCursorUp: one of our dials let go of (or its knob clicked): the order goes ahead */
static int slider_up_pre(DK2ML_Regs* r, void* u)
{
    (void)u; void* sl = (void*)r->rcx;
    if (sl) for (auto& d : g_dials) if (d.wp && d.slider == sl && !d.button) { d.letGo = true; break; }
    return DK2ML_CALL_ORIGINAL;
}
/* 0.3.3: GUI::Item::ExecuteOnEvent(item, type, pos): our confirm button clicked; its cloned Stop Suppression event not run */
static int64_t g_evClick = 2;
static int item_event_pre(DK2ML_Regs* r, void* u)
{
    (void)u; void* it = (void*)r->rcx; if (!it) return DK2ML_CALL_ORIGINAL;
    for (auto& d : g_dials) if (d.wp && d.button == it) {
        if ((int64_t)(int32_t)(uint32_t)r->rdx == g_evClick) {
            d.letGo = true;
            static int logs; if (logs++ < 6) LOGV("open dial: order %u confirmed with the button", d.wp);
        }
        return DK2ML_SKIP_ORIGINAL;
    }
    return DK2ML_CALL_ORIGINAL;
}
/* 0.3.3: the dial gone (ActionWP_Client::RemoveVisuals deletes it): its button goes too */
static int remove_visuals_pre(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* wp = (unsigned char*)r->rcx; if (!wp || o_wpSlider < 0) return DK2ML_CALL_ORIGINAL;
    void* sl = F<void*>(wp, o_wpSlider);
    if (sl) for (auto& d : g_dials) if (d.slider == sl) {
        if (d.button && g_guiMgr && *g_guiMgr) g_deleteItem(*g_guiMgr, d.button);
        d.button = NULL; d.slider = NULL; break;
    }
    return DK2ML_CALL_ORIGINAL;
}

/* ActionWP_Client::GetDefaultAction(human, entity, pos, &type, ...): Open, not nothing or Close, on a loose door off the wall */
static int default_action_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rdx; r->scratch[1] = r->r9; return DK2ML_CALL_ORIGINAL; }
static void default_action_post(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* e = (unsigned char*)r->scratch[0]; int32_t* type = (int32_t*)r->scratch[1];
    if (e && type && g_doorListS) {   /* 0.5.7: a failed breach: kick it */
        uint32_t hid = F<uint32_t>(e, o_id); Half* hf = half_find(hid);
        if (hf && hf->failed && find_by_id(g_doorList, hid) == e && *type == (int32_t)g_actOpen) {
            *type = (int32_t)g_actKick; static int logs; if (logs++ < 4) LOGV("door %u: a failed breach: Kick offered, not Open", hid);
            return;
        }
    }
    if (!g_openLoose || !e || !type || !g_doorListS) return;
    uint32_t id = F<uint32_t>(e, o_id);
    if (find_by_id(g_doorList, id) != e) return;   /* not a door */
    unsigned char* s = find_by_id(g_doorListS, id); if (!s) return;
    Kick* k = kick_find(s, id); if (!k || k->state < 1 || k->goalOn) return;
    /* 0.3.9 (the user: "if its more than 50% of the open, it option is close, if its below 50%, they open"): by how far
     * it stands open of its full swing, not by whether it is at its "wall" (a door opened with the dial has its wall where
     * the dial put it, so a third-open door offered Close) */
    unsigned char* tpl = o_tplS >= 0 ? F<unsigned char*>(s, o_tplS) : NULL;
    float open = o_doorOpenAngle >= 0 ? F<float>(s, o_doorOpenAngle) : 0.0f;
    if (!(open > 5.0f)) open = tpl && o_tplOpenAngle >= 0 ? *(float*)(tpl + o_tplOpenAngle) : 90.0f;
    if (!(open > 5.0f)) open = 90.0f;
    float frac = fabsf(F<float>(s, o_curAngle)) / open;
    if (frac >= 0.5f) return;   /* half open or more: the game's own (Close) */
    int32_t was = *type; *type = (int32_t)g_actOpen;
    static int logs; if (logs++ < 4) LOGV("loose door %u (%.0f %% open): Open offered (was order %d)", id, frac * 100.0f, was);
}

/* ActionWP_Server::ActionDoorOpen: an Open order's angle; on a loose door, the swing */
/* 0.3.5: orders whose Open went to the game: their step keeps being called after the door has swung (and is now loose
 * on its hinges), and took the loose-door path, which marked the door pushed (so walking into it shut it) */
static uint32_t g_wentToGame[16]; static int g_wentNext;
static bool went_to_game(uint32_t aw) { for (uint32_t x : g_wentToGame) if (x && x == aw) return true; return false; }
static int action_open_pre(DK2ML_Regs* r, void* u)
{
    (void)u; unsigned char* aw = (unsigned char*)r->rcx;
    if (!aw || !g_doorListS || o_swAction < 0) return DK2ML_CALL_ORIGINAL;
    unsigned char* act = aw + o_swAction;
    if (*(int32_t*)(act + o_actType) != (int32_t)g_actOpen || *(int32_t*)(act + o_actGocode) != 0) return DK2ML_CALL_ORIGINAL;
    uint32_t id = *(uint32_t*)(act + o_actTarget);
    unsigned char* s = find_by_id(g_doorListS, id); if (!s) return DK2ML_CALL_ORIGINAL;
    { Half* hf = half_find(id);
      if (hf && hf->failed) {   /* 0.5.7: a failed breach: the Open order is done at once, the door as it is */
        static int logs; if (logs++ < 6) LOGV("door %u: a failed breach: the Open order ends (kick it)", id);
        r->rax = 1; return DK2ML_SKIP_ORIGINAL;
      } }
    float mark = *(float*)(act + o_actV2);
    bool waiting = fabsf(mark - ANGLE_MARK) < 1000.0f, confirmed = fabsf(mark - ANGLE_CONFIRMED) < 1000.0f, has = waiting || confirmed;
    float want = mark - (confirmed ? ANGLE_CONFIRMED : ANGLE_MARK);
    /* 0.5.19 (the user: "tried to walk through door after using a charge and it blocked with the door UI"): a door a
     * charge (or a kick, a push) left loose and ajar gets Open orders from a path through it, and since 0.5.15 their
     * dials are up at once, so the trooper stood waiting for one he was never meant to set. On a loose door he no
     * longer waits: he opens it to the dial's angle as it stands (fully open unless it was moved) */
    if (waiting && g_dialWaits && !door_is_loose(s, id)) {   /* 0.3.1: the dial is up and not let go of yet: the trooper waits at the door */
        static uint32_t loggedWp[8]; static int lw; uint32_t awW = F<uint32_t>(aw, o_id); bool seen = false;
        for (uint32_t x : loggedWp) if (x == awW) seen = true;   /* 0.5.19: once per order, not each frame as two troopers took turns */
        if (!seen) { loggedWp[lw++ & 7] = awW; LOGV("door %u: the trooper waits for the Open order's dial to be let go of", id); }
        r->rax = 0; return DK2ML_SKIP_ORIGINAL;
    }
    Kick* k = kick_find(s, id);
    uint32_t awId = F<uint32_t>(aw, o_id);
    if (went_to_game(awId)) return DK2ML_CALL_ORIGINAL;   /* 0.3.5: this order opened it: the game's own answer (done) */
    if (g_openLoose && k && k->state >= 1 && F<int32_t>(s, o_doorState) == (int32_t)g_stateOpen && F<int32_t>(s, o_doorTimer) <= 0) {
        float goalPhi = k->extraPhi;   /* the wall */
        if (has && fabsf(k->degPerRad) > 1.0f) goalPhi = (want - k->angleHit) / k->degPerRad;
        float shut = -k->turned, lo = k->swing > 0 ? shut : k->extraPhi, hi = k->swing > 0 ? k->extraPhi : shut;
        goalPhi = goalPhi < lo ? lo : goalPhi > hi ? hi : goalPhi;
        k->goalOn = true; k->goalPhi = goalPhi; k->pushed = true; k->state = 1; k->phiV = 0; k->exact = true;
        static int logs; if (logs++ < 6) LOGV("loose door %u opened by order to %s (turn %.2f rad, now %.2f)", id, has ? "the dial's angle" : "the wall", goalPhi, k->phi);
        r->rax = 1; return DK2ML_SKIP_ORIGINAL;   /* done: as the game's own answer for a door already open */
    }
    if (F<int32_t>(s, o_doorState) != (int32_t)g_stateOpen) { g_wentToGame[g_wentNext] = awId; g_wentNext = (g_wentNext + 1) % 16; }
    if (has) {
        Want* w = &g_want[0];
        for (auto& x : g_want) if (x.id == id || !x.id || GetTickCount() - x.tick > 15000) { w = &x; break; }
        w->id = id; w->ang = want; w->tick = GetTickCount(); w->frac = 0;
    }
    return DK2ML_CALL_ORIGINAL;
}
/* Door_Server::Open's end: cut its target and swing time to the order's angle */
static void open_post(DK2ML_Regs* r, void* u)
{
    (void)u; void* s = (void*)r->scratch[0]; if (!s) return;
    uint32_t id = F<uint32_t>(s, o_id);
    Want* w = NULL; for (auto& x : g_want) if (x.id == id && GetTickCount() - x.tick < 15000) { w = &x; break; }
    if (!w) return;
    w->id = 0;
    float tgt = F<float>(s, o_tgtAngle), start = o_startAngle >= 0 ? F<float>(s, o_startAngle) : 0.0f, want = w->ang;
    if (w->frac > 0) want = start + (tgt - start) * w->frac;   /* 0.4.0: a weak charge's share of the swing */
    if (want * tgt < 0 || fabsf(want) >= fabsf(tgt)) { LOGV("door %u: the order's angle %.0f is past where it can open (%.0f): fully open", id, want, tgt); return; }
    { Kick* kk = kick_find(s, id); if (kk) { kk->fullTgt = tgt; kk->hasFull = true; } }   /* 0.3.10: the wall it eases short of */
    F<float>(s, o_tgtAngle) = want;
    unsigned char* tpl = o_tplS >= 0 ? F<unsigned char*>(s, o_tplS) : NULL;
    float full = o_doorOpenAngle >= 0 ? F<float>(s, o_doorOpenAngle) : 0.0f;
    if (tpl && o_tplOpenTime >= 0 && full > 1.0f) {
        int ms = (int)(fabsf(start - want) / full * (float)*(int32_t*)(tpl + o_tplOpenTime)); if (ms < 60) ms = 60;
        if (o_doorTime >= 0) F<int32_t>(s, o_doorTime) = ms;
        F<int32_t>(s, o_doorTimer) = ms;
    }
    Kick* k = kick_find(s, id); if (k) k->exact = true;
    static int logs; if (logs++ < 6) LOGV("door %u opened to game angle %.0f by %s (fully open %.0f)", id, want, w->frac > 0 ? "a weak charge" : "the order's dial", tgt);
}

/* ---------------- 0.2.4: thrown doors in replays (2026-12-13) ----------------
 * The user: "Doors should act the exact same in replays". A replay plays the mission's recorded snapshots: the server
 * never runs, so Door_Server::TakeDamage never says a charge went off, and a thrown door's flight is our own client
 * physics, which nothing recorded: replays showed the game's own swing. Everything else here acts on the SERVER door
 * (kicks bouncing, loose doors, shots and pushes, a kick stopped by someone), which the recording has.
 * So during a mission each thrown door's pose (its entity origin and rotation) is recorded against the game clock
 * (GameCommon::m_gameTime, which a replay runs on too) up to 60 times a second until it lies still, and kept in the
 * mission's replay file (dk2ml's replay data, key "liller.overpressure.doors"). While a replay plays, each door
 * recorded is put where it was at that moment, after the game's own update: the same flight, bounces and landing,
 * skipping back and forth included. Before its first moment the door is the game's. */
#define RP_DOORS 32
#define RP_KEYS 600
struct RpKey { int32_t t; float o[3], q[4]; };   /* 32 bytes: game ms, entity origin, rotation (x y z w) */
struct RpTrack { uint32_t id; int n; RpKey k[RP_KEYS]; };
static RpTrack g_rec[RP_DOORS]; static int g_nRec;   /* this mission's (recording) */
static RpTrack g_play[RP_DOORS]; static int g_nPlay;  /* the replay's (from its file) */
static bool g_replayNow; static int g_replayLogs;
static void** g_clientPtr; static int32_t o_gameTime = -1;
static bool game_ms(int32_t* t)
{
    if (!g_clientPtr || !*g_clientPtr || o_gameTime < 0) return false;
    *t = *(const int32_t*)((const unsigned char*)*g_clientPtr + o_gameTime); return true;
}
static int32_t g_recLast = -1;   /* the game time of the newest key: a clock gone back is a new mission */
static void rec_key(const Door* d, bool force)
{
    int32_t t; if (g_replayNow || !game_ms(&t)) return;
    /* a new mission (or a restart) starts its clock again: last mission's flights go (the replay save, which clears
     * them too, can come after the next map has loaded, so a map load doesn't) */
    if (g_recLast >= 0 && t + 1000 < g_recLast) g_nRec = 0;
    g_recLast = t;
    RpTrack* r = NULL; for (int i = 0; i < g_nRec; i++) if (g_rec[i].id == d->id) { r = &g_rec[i]; break; }
    if (!r) { if (g_nRec >= RP_DOORS) return; r = &g_rec[g_nRec++]; r->id = d->id; r->n = 0; }
    if (r->n > 0 && !force && t - r->k[r->n - 1].t < 16) return;
    if (r->n > 0 && t < r->k[r->n - 1].t) return;
    if (r->n >= RP_KEYS) return;
    V3 R[3]; q_to_r(d->q, R); V3 o = d->x - rot(R, d->cl);
    RpKey& k = r->k[r->n++]; k.t = t; memcpy(k.o, &o, 12); k.q[0] = d->q.x; k.q[1] = d->q.y; k.q[2] = d->q.z; k.q[3] = d->q.w;
}
static void rp_save(DK2ML_ReplayWriter* out, void* u)
{
    (void)u;
    if (!g_nRec) return;
    uint32_t hdr[2] = { 1u /* version */, (uint32_t)g_nRec };
    api->ReplayWrite(out, hdr, sizeof hdr);
    for (int i = 0; i < g_nRec; i++) {
        uint32_t th[2] = { g_rec[i].id, (uint32_t)g_rec[i].n };
        api->ReplayWrite(out, th, sizeof th);
        api->ReplayWrite(out, g_rec[i].k, sizeof(RpKey) * (size_t)g_rec[i].n);
    }
    LOGV("replay: %d thrown door(s) kept in the replay file", g_nRec);
    g_nRec = 0; g_recLast = -1;   /* kept: the next mission starts afresh */
}
static void rp_load(const void* data, size_t size, void* u)
{
    (void)u; g_nPlay = 0; g_replayLogs = 0;
    const unsigned char* p = (const unsigned char*)data; size_t at = 0;
    if (!p || size < 8) return;
    uint32_t ver, n; memcpy(&ver, p, 4); memcpy(&n, p + 4, 4); at = 8;
    if (ver != 1 || n > RP_DOORS) { api->Log("replay: thrown doors' data not read (version %u, %u doors)", ver, n); return; }
    for (uint32_t i = 0; i < n; i++) {
        if (at + 8 > size) break;
        uint32_t id, kn; memcpy(&id, p + at, 4); memcpy(&kn, p + at + 4, 4); at += 8;
        if (kn > RP_KEYS || at + sizeof(RpKey) * (size_t)kn > size) { api->Log("replay: thrown doors' data cut short"); break; }
        RpTrack& r = g_play[g_nPlay]; r.id = id; r.n = (int)kn; memcpy(r.k, p + at, sizeof(RpKey) * (size_t)kn); at += sizeof(RpKey) * (size_t)kn;
        bool ok = r.n > 0; for (int k = 0; k < r.n && ok; k++) for (int j = 0; j < 3; j++) ok = isfinite(r.k[k].o[j]) && isfinite(r.k[k].q[j]);
        if (ok) g_nPlay++;
    }
    LOGV("replay: %d thrown door(s) to play back", g_nPlay);
}
/* the recorded pose of door id at game time t; false before its first moment (the game's own then) */
static bool rp_pose(uint32_t id, int32_t t, V3* o, Q* q)
{
    for (int i = 0; i < g_nPlay; i++) {
        const RpTrack& r = g_play[i]; if (r.id != id) continue;
        if (t < r.k[0].t) return false;
        int a = 0; while (a + 1 < r.n && r.k[a + 1].t <= t) a++;
        const RpKey& A = r.k[a]; const RpKey& B = r.k[a + 1 < r.n ? a + 1 : a];
        float f = B.t > A.t ? (float)(t - A.t) / (float)(B.t - A.t) : 0.0f; if (f > 1) f = 1;
        *o = v3(A.o[0] + (B.o[0] - A.o[0]) * f, A.o[1] + (B.o[1] - A.o[1]) * f, A.o[2] + (B.o[2] - A.o[2]) * f);
        float s = A.q[0] * B.q[0] + A.q[1] * B.q[1] + A.q[2] * B.q[2] + A.q[3] * B.q[3], sg = s < 0 ? -1.0f : 1.0f;
        float x = A.q[0] + (B.q[0] * sg - A.q[0]) * f, y = A.q[1] + (B.q[1] * sg - A.q[1]) * f, z = A.q[2] + (B.q[2] * sg - A.q[2]) * f, w = A.q[3] + (B.q[3] * sg - A.q[3]) * f;
        float l = sqrtf(x * x + y * y + z * z + w * w); if (l < 1e-6f) return false;
        q->x = x / l; q->y = y / l; q->z = z / l; q->w = w / l;
        return true;
    }
    return false;
}
static void rp_apply(void* e, uint32_t id)
{
    int32_t t; V3 o; Q q;
    if (!g_replayNow || !g_nPlay || !game_ms(&t) || !rp_pose(id, t, &o, &q)) return;
    float s = F<float>(e, o_scale); if (!(s > 0.05f && s < 20.0f)) s = 1.0f;
    float qa[4] = { q.x, q.y, q.z, q.w };
    alignas(16) float m3[16]; g_quatToM3(qa, m3);
    g_setTransformRaw(e, &o.x, m3, s);
    memcpy((unsigned char*)e + o_srcOrigin, &o, 12); memcpy((unsigned char*)e + o_dstOrigin, &o, 12);
    memcpy((unsigned char*)e + o_srcRot, qa, 16); memcpy((unsigned char*)e + o_dstRot, qa, 16);
    if (o_moved >= 0) F<bool>(e, o_moved) = true;
    if (g_replayLogs < 6) { g_replayLogs++; LOGV("replay: door %u played back at %d ms", id, (int)t); }
}
static void rp_frame(void)
{
    g_replayNow = api->structSize > offsetof(DK2ML_API, IsReplaying) && api->IsReplaying && api->IsReplaying();
    if (!g_replayNow || !g_nPlay) return;
    for (int i = 0; i < g_nPlay; i++) { void* e = find_by_id(g_doorList, g_play[i].id); if (e) rp_apply(e, g_play[i].id); }
}

/* Door_Client::Update and Net_SerializeStateRead: a thrown door's pose put back after them */
static int client_update_pre(DK2ML_Regs* r, void* u) { (void)u; r->scratch[0] = r->rcx; if (u) g_doorUpdates++; return DK2ML_CALL_ORIGINAL; }
static void client_update_post(DK2ML_Regs* r, void* u)
{
    (void)u; void* e = (void*)r->scratch[0]; if (!e) return;
    uint32_t id = F<uint32_t>(e, o_id);
    Door* d = door_find(e, id);
    if (d) door_apply(d);
    else if (g_replayNow) rp_apply(e, id);   /* 0.2.4: a replay: the door's recorded flight */
}

/* ---------------- the hand on the door: drawn by OVERPRESSURE Misc (2026-12-13) ----------------
 * Doors notes who walks into which loose door (touch_note, on the server) and shares it with the door's box; Misc bends
 * their left arm onto the door (tools/shared/opfx_doorhand.h). While Misc says their hand is on it, the door is kept at
 * arm's length; otherwise the body pushes it. Moved out of here: the arm solver (0.1.19-0.1.38), now in Misc. */
static int touches_get(uint32_t* human, uint32_t* door, float* age, int max)
{
    double t = now_s(); int n = 0;
    for (auto& x : g_touch) {
        if (n >= max || !x.human || t - x.t > 2.0) continue;
        human[n] = x.human; door[n] = x.door; age[n] = (float)(t - x.t); n++;
    }
    return n;
}
static bool touch_box(uint32_t id, float origin[3], float axes[9], float centre[3], float half[3])
{
    void* door = find_by_id(g_doorList, id);
    if (!door) return false;
    V3 o, a[3], cl, he; pose_of(door, &o, a); door_box(door, F<float>(door, o_scale), &cl, &he);
    memcpy(origin, &o, 12); for (int i = 0; i < 3; i++) memcpy(axes + 3 * i, &a[i], 12);
    memcpy(centre, &cl, 12); memcpy(half, &he, 12);
    return true;
}
static const OpfxDoorTouches g_touchIface = { sizeof(OpfxDoorTouches), touches_get, touch_box };
/* 0.5.0: doors broken in half, for the engine's door damage */
static int half_get(uint32_t id, float* cut, float* seed) { Half* h = half_find(id); if (!h) return 0; if (cut) *cut = h->cut; if (seed) *seed = h->seed; return 1; }
static int half_box(uint32_t id, float origin[3], float axes[9], float centre[3], float half[3]) { return touch_box(id, origin, axes, centre, half) ? 1 : 0; }
static const OpfxDoorHalves g_halfIface = { sizeof(OpfxDoorHalves), half_get, half_box };
/* its collision, on the server and client doors, in whichever collision world holds it: COL_VISION_BLOCK taken off (the
 * game's own SetEntityShapesFilterFlags, which it uses to ignore an entity for one ray; userFlags is what it puts back).
 * Checked every frame: anything of the game's that put the flag back is undone. */
typedef void (*SetShapeFlagsFn)(void* rec, uint32_t flags);
static SetShapeFlagsFn g_setShapeFlags; static void** g_gameServer;
static int32_t o_colIdx = -1, o_cwPool = -1, o_ceUser = -1, o_ceFlags = -1; static uint32_t sz_ce, g_visionBlock;
static void half_unblock(const void* w, unsigned char* ent)
{
    if (!w || !ent) return;
    unsigned char* impl = *(unsigned char* const*)w; if (!impl) return;
    int32_t idx = F<int32_t>(ent, o_colIdx); if (idx < 0 || idx >= 10000) return;
    unsigned char* rec = impl + o_cwPool + (size_t)idx * sz_ce;
    if (F<unsigned char*>(rec, o_ceUser) != ent) return;
    uint32_t fl = F<uint32_t>(rec, o_ceFlags); if (!(fl & g_visionBlock)) return;
    /* 0.5.20 (the user: "half door is blocking vision", the view cone stopped at a failed breach): Entity_Common::
     * UpdateFOVData does anything only while the entity blocks sight (COL_VISION_BLOCK), and the game had put the door in
     * the field of view as a blocker (made CLOSED at 0.5.7's jam, its flags set again). So it is taken out of the field of
     * view first (mode 1, the one that needs no shapes: remove), while the flag still lets it, then the flag goes */
    if (g_fovData) g_fovData(ent, 1);
    fl &= ~g_visionBlock; F<uint32_t>(rec, o_ceFlags) = fl; g_setShapeFlags(rec, fl);
    static int logs; if (logs++ < 6) LOGV("door %u broken in half: it no longer blocks sight (collision flags %#x)", F<uint32_t>(ent, o_id), fl);
}
/* 0.5.2 (the user: "we want shots to pass over the broken part"): a ray's hits (RaycastMultipleHitsBounded: bullets'
 * TraceBullet among them) on a broken door above where it broke are dropped, and the ray is cast on from past the door,
 * so the round flies on to whatever is behind. The game's hit filter (FilterOutBulletCollisions) can't do this: it is
 * asked per entity, before any point is known. */
typedef int (*RayMultiFn)(const void* world, const void* params, void* out, uint32_t max);
static RayMultiFn g_rayMulti; static thread_local bool g_inRecast; static int32_t o_rrPos = -1, o_rrEnt = -1, o_rrBlock = -1;
static bool half_above(const unsigned char* ent, V3 hit)
{
    if (!ent) return false;
    Half* h = half_find(*(const uint32_t*)(ent + o_id)); if (!h) return false;
    void* e = (void*)ent;
    if (find_by_id(g_doorListS, h->id) != e && find_by_id(g_doorList, h->id) != e) return false;
    V3 o, a[3], cl, he; pose_of(e, &o, a); door_box(e, F<float>(e, o_scale), &cl, &he);
    float lo = 1e9f, hi = -1e9f;
    for (int c = 0; c < 8; c++) {
        V3 l = v3(cl.x + (c & 1 ? he.x : -he.x), cl.y + (c & 2 ? he.y : -he.y), cl.z + (c & 4 ? he.z : -he.z));
        float y = o.y + a[0].y * l.x + a[1].y * l.y + a[2].y * l.z; if (y < lo) lo = y; if (y > hi) hi = y;
    }
    return hit.y > lo + (hi - lo) * h->cut + 0.03f;
}
static int ray_multi_pre(DK2ML_Regs* r, void* u)
{
    (void)u; r->scratch[0] = r->rcx; r->scratch[1] = r->rdx; r->scratch[2] = r->r8; r->scratch[3] = r->r9;
    return DK2ML_CALL_ORIGINAL;
}
static void ray_multi_post(DK2ML_Regs* r, void* u)
{
    (void)u;
    if (g_inRecast || !g_halfOk || o_rrPos < 0 || o_rrEnt < 0) return;
    bool any = false; for (auto& h : g_half) if (h.id) { any = true; break; } if (!any) return;
    int n = (int)(int32_t)(uint32_t)r->rax; uint32_t max = (uint32_t)r->scratch[3];
    unsigned char* out = (unsigned char*)r->scratch[2]; const unsigned char* prm = (const unsigned char*)r->scratch[1]; const void* w = (const void*)r->scratch[0];
    if (n <= 0 || !out || !prm || !w || max == 0 || max > 4096) return;
    for (int pass = 0; pass < 3; pass++) {
        int j = -1;
        for (int i = 0; i < n; i++) { unsigned char* h = out + (size_t)i * sz_rr; if (half_above(F<const unsigned char*>(h, o_rrEnt), F<V3>(h, o_rrPos))) { j = i; break; } }
        if (j < 0) break;
        unsigned char* hj = out + (size_t)j * sz_rr;
        float dHit = F<float>(hj, o_rrDist); bool blocked = o_rrBlock >= 0 ? F<bool>(hj, o_rrBlock) : true;
        memmove(hj, hj + sz_rr, (size_t)(n - j - 1) * sz_rr); n--;
        static int logs; if (logs++ < 6) LOGV("a ray went over a broken door's missing top half (%.1f m along it): cast on past it", dHit);
        if (!blocked) continue;
        /* cast on from just past the door; the hits found are added (the ray stopped at the door, so none lay behind it) */
        alignas(16) unsigned char p2[256]; memcpy(p2, prm, sz_rp);
        V3 dir = F<V3>(p2, o_rpDir); float off = dHit + 0.12f, rest = F<float>(p2, o_rpDist) - off;
        if (rest <= 0.05f || (uint32_t)n >= max) break;
        F<V3>(p2, o_rpOrigin) = F<V3>(p2, o_rpOrigin) + dir * off; F<float>(p2, o_rpDist) = rest;
        g_inRecast = true; int m = g_rayMulti(w, p2, out + (size_t)n * sz_rr, max - (uint32_t)n); g_inRecast = false;
        if (m < 0) m = 0;
        for (int i = 0; i < m; i++) F<float>(out + (size_t)(n + i) * sz_rr, o_rrDist) += off;
        n += m;
    }
    /* nearest first, as the game's own come (the hits cast on from past the door were added at the end) */
    for (int i = 1; i < n; i++) {
        alignas(16) unsigned char tmp[256]; memcpy(tmp, out + (size_t)i * sz_rr, sz_rr); float di = F<float>(tmp, o_rrDist); int k = i - 1;
        while (k >= 0 && F<float>(out + (size_t)k * sz_rr, o_rrDist) > di) { memcpy(out + (size_t)(k + 1) * sz_rr, out + (size_t)k * sz_rr, sz_rr); k--; }
        memcpy(out + (size_t)(k + 1) * sz_rr, tmp, sz_rr);
    }
    r->rax = (uint64_t)(uint32_t)n;
}
/* 0.5.6 (the user: "my guys arn't shooting through the door at enemies. They can see enemies but not shoot"): the AI's
 * line of fire and cover tests (AI::Human_GetLOS, _ShootSpotRaytraceHelper, sFirearmTarget::GetTargetState, ...) are
 * single rays (RaycastClosestHit) that still met the door's missing top. One that meets a broken door above where it
 * broke is cast on from past it, unless it asks about movement (COL_MOVEMENT_BLOCK): nothing walks through it. */
static uint32_t g_moveBlock;
static int ray_closest_pre(DK2ML_Regs* r, void* u)
{
    (void)u; r->scratch[0] = r->rcx; r->scratch[1] = r->rdx; r->scratch[2] = r->r8;
    return DK2ML_CALL_ORIGINAL;
}
static void ray_closest_post(DK2ML_Regs* r, void* u)
{
    (void)u;
    if (g_inRecast || !g_halfOk || !(r->rax & 0xFF) || o_rrPos < 0 || o_rrEnt < 0) return;
    bool any = false; for (auto& h : g_half) if (h.id) { any = true; break; } if (!any) return;
    const void* w = (const void*)r->scratch[0]; unsigned char* prm = (unsigned char*)r->scratch[1]; unsigned char* res = (unsigned char*)r->scratch[2];
    if (!w || !prm || !res) return;
    if (F<uint32_t>(prm, o_rpFlags) & g_moveBlock) return;
    float total = F<float>(prm, o_rpDist); V3 o0 = F<V3>(prm, o_rpOrigin), dir = F<V3>(prm, o_rpDir);
    for (int pass = 0; pass < 3; pass++) {
        if (!half_above(F<const unsigned char*>(res, o_rrEnt), F<V3>(res, o_rrPos))) return;
        float off = F<float>(res, o_rrDist) + 0.12f, rest = total - off;
        static int logs; if (logs++ < 6) LOGV("a single ray (flags %#x) went over a broken door's missing top half: cast on past it", F<uint32_t>(prm, o_rpFlags));
        bool hit = false;
        if (rest > 0.05f) {
            alignas(16) unsigned char p2[256]; memcpy(p2, prm, sz_rp);
            F<V3>(p2, o_rpOrigin) = o0 + dir * off; F<float>(p2, o_rpDist) = rest;
            g_inRecast = true; hit = g_raycastRaw(w, p2, res); g_inRecast = false;
        }
        if (!hit) {   /* as the game leaves a miss: no entity, the ray's end, its full length */
            memset(res, 0, sz_rr); F<V3>(res, o_rrPos) = o0 + dir * total; F<float>(res, o_rrDist) = total;
            r->rax &= ~(uint64_t)0xFF; return;
        }
        F<float>(res, o_rrDist) += off;   /* from the ray's own origin again */
    }
}
/* 0.5.7: a failed breach that has swung its 10 %: shut again where it stands (as kick_write places a door) */
static void half_settle(void)
{
    if (!g_doorListS || o_doorState < 0 || o_doorTimer < 0) return;
    for (auto& h : g_half) {
        if (!h.id || !h.failed || h.settled) continue;
        unsigned char* s = find_by_id(g_doorListS, h.id); if (!s) continue;
        int32_t st = F<int32_t>(s, o_doorState);
        if (st == (int32_t)g_stateClosed) { h.settled = true; continue; }   /* never swung (blocked): shut as it was */
        if (st != (int32_t)g_stateOpen || F<int32_t>(s, o_doorTimer) > 0) continue;   /* still swinging */
        float ang = F<float>(s, o_curAngle);
        F<int32_t>(s, o_doorState) = (int32_t)g_stateClosed; F<int32_t>(s, o_doorTimer) = 0;
        Kick* k = kick_find(s, h.id); if (k) k->s = NULL;
        V3 o; alignas(16) float m3[16];
        if (door_pose_at(s, ang, &o, m3)) place_door(s, &o.x, m3, F<float>(s, o_scale));   /* 0.6.3: called two functions the game no longer has */
        F<float>(s, o_curAngle) = ang; F<float>(s, o_tgtAngle) = ang;
        h.settled = true;
        static int logs; if (logs++ < 6) LOGV("door %u: a failed breach: jammed %.0f degrees ajar, shut there (kick it)", h.id, ang);
    }
}
static void half_step(void)
{
    if (!g_halfOk) return;
    half_settle();
    bool any = false; for (auto& h : g_half) if (h.id) { any = true; break; } if (!any) return;
    const void* wc = world(); void* gs = g_gameServer ? *g_gameServer : NULL; const void* ws = gs ? F<const void*>(gs, o_gcCol) : NULL;
    opfx_fov_acquire();
    for (auto& h : g_half) {
        if (!h.id) continue;
        unsigned char* es = g_doorListS ? find_by_id(g_doorListS, h.id) : NULL; unsigned char* ec = find_by_id(g_doorList, h.id);
        const void* ws2[2] = { ws, wc };
        for (const void* w : ws2) { if (!w) continue; half_unblock(w, es); half_unblock(w, ec); }
    }
    opfx_fov_release();
}
static const OpfxDoorHand* misc_hand(void)
{
    const OpfxDoorHand* h = (const OpfxDoorHand*)api->GetInterface(OPFX_DOOR_HAND_IFACE, 1, NULL);
    return h && h->structSize >= sizeof(OpfxDoorHand) ? h : NULL;
}
/* the server's fields for "about to shoot" (engaged) */
static void engaged_init(void)
{
    o_targets = api->GetFieldOffset("Entity_Common", "m_targets"); o_listCount = api->GetFieldOffset("List<unsigned int>", "m_elements");
    o_adsS = api->GetFieldOffset("Human_Server", "m_aimingDownSights");
    LOGV("hand push: off to shoot by server targets %d (count %d), sights %d", o_targets, o_listCount, o_adsS);
}

/* 0.1.46: the shared physics world: every thrown door (flying or at rest) and every door loose on its hinges, as a box
 * with its velocity, for overpressure_brass (casings knocked by doors) and overpressure_drag (dragged bodies against doors) */
static void doors_publish(void)
{
    static OpfxPhysBox out[OPFX_PHYS_MAXBOX]; int n = 0;
    if (g_publish) {
        for (auto& d : g_d) {
            if (!d.e || n >= OPFX_PHYS_MAXBOX) continue;
            V3 R[3]; q_to_r(d.q, R);
            OpfxPhysBox& b = out[n++]; memset(&b, 0, sizeof b);
            memcpy(b.c, &d.x, 12); for (int i = 0; i < 3; i++) memcpy(b.ax[i], &R[i], 12);
            memcpy(b.he, &d.he, 12);
            if (!d.asleep) { memcpy(b.v, &d.v, 12); memcpy(b.w, &d.w, 12); }
            b.id = d.id; b.kind = OPFX_BOX_THROWN;
        }
        double t = now_s();
        for (auto& k : g_k) {
            if (!k.s || n >= OPFX_PHYS_MAXBOX || k.wa < 0) continue;
            void* e = find_by_id(g_doorList, k.id); if (!e || door_find(e, k.id)) continue;   /* the client's door: as drawn */
            V3 o, a[3]; pose_of(e, &o, a);
            V3 c = o + rot(a, k.cl);
            float yaw = atan2f(a[k.wa].x, a[k.wa].z);
            V3 v = v3(0, 0, 0), w = v3(0, 0, 0);
            float pdt = (float)(t - k.pubT);
            if (k.pubOk && pdt > 0.001f && pdt < 0.2f) { v = (c - k.pubC) * (1.0f / pdt); w = v3(0, wrap_pi(yaw - k.pubYaw) / pdt, 0); }
            k.pubOk = true; k.pubC = c; k.pubYaw = yaw; k.pubT = t;
            OpfxPhysBox& b = out[n++]; memset(&b, 0, sizeof b);
            memcpy(b.c, &c, 12); for (int i = 0; i < 3; i++) memcpy(b.ax[i], &a[i], 12);
            memcpy(b.he, &k.he, 12); memcpy(b.v, &v, 12); memcpy(b.w, &w, 12);
            b.id = k.id; b.kind = OPFX_BOX_LOOSE;
        }
    }
    opfx_phys_put_boxes(out, n);
}

static void on_frame(const DK2ML_Event* ev, void* u)
{
    (void)u; if (ev) g_frameEvTick = GetTickCount();
    float dt = g_frameDt * 0.001f; g_frameDt = 0;
    rp_frame();   /* 0.2.4 */
    half_step();   /* 0.5.0 */
    for (auto& x : g_pend) {
        if (!x.id) continue;
        if (GetTickCount() - x.tick > 3000) { LOGV("door %u: no client door found to throw", x.id); x.id = 0; continue; }
        void* e = find_by_id(g_doorList, x.id);
        if (!e) continue;
        if (!door_find(e, x.id) && g_on) door_start(e, x.id, x.away, x.f > 0 ? x.f : 1.0f);
        x.id = 0;
    }
    for (auto& d : g_d) {
        if (!d.e) continue;
        if (find_by_id(g_doorList, d.id) != d.e) { d.e = NULL; continue; }   /* gone (or its memory reused) */
        bool wasAsleep = d.asleep;
        door_step(&d, dt);
        door_hits(&d);
        door_apply(&d);
        if (!wasAsleep) rec_key(&d, d.asleep);   /* 0.2.4: its flight, for the replay (the last pose when it settles) */
    }
    doors_publish();
}

static void on_map(const DK2ML_Event* e, void* u)
{
    (void)e; (void)u;
    memset(g_d, 0, sizeof g_d); memset(g_pend, 0, sizeof g_pend); memset(g_k, 0, sizeof g_k); memset(g_mov, 0, sizeof g_mov); memset(g_shots, 0, sizeof g_shots);
    memset(g_touch, 0, sizeof g_touch); memset(g_half, 0, sizeof g_half);
    memset(g_dials, 0, sizeof g_dials); memset(g_want, 0, sizeof g_want); memset(g_wentToGame, 0, sizeof g_wentToGame);   /* 0.3.12: a new mission's orders */
}
/* ---------------- settings (Modloader screen, settings.ini) ---------------- */
static wchar_t g_ini[512];
struct Setting { const wchar_t* key; DK2ML_OptionType type; void* v; const char* label; const char* tip; float lo, hi; const char* fmt; float def; };
static Setting g_settings[] = {
    { L"enabled", DK2ML_OPTION_BOOL, &g_on, "Charges blow doors off", "A breaching charge throws the door off its hinges as a physics body. Off: the game's swing", 0, 0, NULL, 1 },
    { L"allThrow", DK2ML_OPTION_BOOL, &g_allThrow, "Every charge blows doors off", "Every charge throws the door off its hinges, as before 0.4.0. Off: what a charge does depends on its blast force (a slap charge pushes the door open, a door charge slams it open or breaks it, a demolition charge knocks it out or breaks it in half, a breaching charge vaporizes it)", 0, 0, NULL, 0 },
    { L"force", DK2ML_OPTION_FLOAT, &g_force, "Blast force", "How hard the door is thrown", 0.3f, 2.0f, "%.2f", 1.0f },
    { L"bounce", DK2ML_OPTION_FLOAT, &g_bounce, "Bounciness", "How much of its speed the door keeps when it hits something hard", 0.0f, 0.6f, "%.2f", 0.2f },
    { L"kicks", DK2ML_OPTION_BOOL, &g_kickOn, "Kicked doors bounce", "A kicked door slams into the wall and bounces back a little way. Off: it stops dead at the wall", 0, 0, NULL, 1 },
    { L"kickBounce", DK2ML_OPTION_FLOAT, &g_kickBounce, "Kick bounce", "How far a kicked door bounces back off the wall", 0.2f, 2.0f, "%.2f", 1.0f },
    { L"kickHits", DK2ML_OPTION_BOOL, &g_kickHits, "Kicked doors hit people", "A kicked or blasted door that swings into someone behind it stuns them and stops there", 0, 0, NULL, 1 },
    { L"shotsToBreak", DK2ML_OPTION_FLOAT, &g_shotsToBreak, "Bullets to break a door", "A door hit by this many bullets comes off its hinges and falls (0: never)", 0.0f, 100.0f, "%.0f", 30.0f },
    { L"handDoors", DK2ML_OPTION_BOOL, &g_handOn, "Opened doors swing free", "A door opened by hand or with a tool stays loose on its hinges: people walking into it push it, even shut", 0, 0, NULL, 1 },
    { L"shotNudge", DK2ML_OPTION_FLOAT, &g_shotNudge, "Shots push loose doors", "How hard a bullet swings a door hanging loose on its hinges (0: not at all)", 0.0f, 3.0f, "%.2f", 1.0f },
    { L"closeSound", DK2ML_OPTION_BOOL, &g_closeSfx, "Sound when a loose door shuts", "A loose door pushed shut plays its close sound", 0, 0, NULL, 1 },
    { L"sharePhysics", DK2ML_OPTION_BOOL, &g_publish, "Doors in the shared physics", "Thrown and loose doors are shared with OVERPRESSURE Brass and OVERPRESSURE Drag: casings bounce off them, dragged bodies meet them", 0, 0, NULL, 1 },
    { L"bodyPush", DK2ML_OPTION_BOOL, &g_bodyPush, "Dragged bodies push loose doors", "A body dragged into a door loose on its hinges (OVERPRESSURE Drag) swings it", 0, 0, NULL, 1 },
    { L"openDial", DK2ML_OPTION_BOOL, &g_openDial, "Dial on Open orders", "Right-click Open in the action menu for a dial: turn it to set how far the door opens (left-click opens it the game's way)", 0, 0, NULL, 1 },
    { L"openLoose", DK2ML_OPTION_BOOL, &g_openLoose, "Open loose doors", "A door swinging loose on its hinges, off the wall, can be ordered open again (to the dial's angle, or the wall)", 0, 0, NULL, 1 },
    { L"bodyHits", DK2ML_OPTION_BOOL, &g_bodyHits, "Thrown doors hit bodies", "A door blown off its hinges bounces off bodies lying in its way (OVERPRESSURE Drag's ragdolls)", 0, 0, NULL, 1 },
};
static float setting_get(const Setting& s) { return s.type == DK2ML_OPTION_BOOL ? (*(bool*)s.v ? 1.f : 0.f) : *(float*)s.v; }
static void setting_set(const Setting& s, float v)
{
    if (s.type == DK2ML_OPTION_FLOAT) { v = v < s.lo ? s.lo : v > s.hi ? s.hi : v; *(float*)s.v = v; } else *(bool*)s.v = v != 0;
}
static void settings_save(const DK2ML_Option*, void*)
{
    if (!g_ini[0]) return;
    for (const Setting& s : g_settings) { wchar_t buf[32]; swprintf(buf, 32, L"%.3f", setting_get(s)); WritePrivateProfileStringW(L"settings", s.key, buf, g_ini); }
}
static void settings_load(void)
{
    const wchar_t* dir = api->GetConfigDir(); if (!dir || !dir[0]) return;
    swprintf(g_ini, 512, L"%lssettings.ini", dir);
    for (const Setting& s : g_settings) {
        wchar_t buf[32]; GetPrivateProfileStringW(L"settings", s.key, L"", buf, 32, g_ini);
        wchar_t* end = NULL; float v = wcstof(buf, &end); if (end != buf && isfinite(v)) setting_set(s, v);
    }
}
static void settings_menu(void)
{
    DK2ML_Option h = {}; h.structSize = sizeof h; h.type = DK2ML_OPTION_HEADER; h.label = "OVERPRESSURE Doors"; api->AddOption(&h);
    for (const Setting& s : g_settings) {
        DK2ML_Option o = {}; o.structSize = sizeof o; o.type = s.type; o.label = s.label; o.tooltip = s.tip; o.value = s.v;
        o.min = s.lo; o.max = s.hi; o.format = s.fmt; o.onChange = settings_save;
        if (api->AddOption(&o) != DK2ML_OK) api->Log("option not added: %s", s.label);
    }
}

static bool hook(const char* name, DK2ML_PreFn pre, DK2ML_PostFn post, void* user)
{
    void* f = api->ResolveSymbol(name);
    if (!f || api->CreateSafeHook(f, pre, post, user) != DK2ML_OK || api->EnableHook(f) != DK2ML_OK) { api->Log("could not hook %s", name); return false; }
    return true;
}

DK2ML_EXPORT int DK2ML_PluginInit(const DK2ML_API* a, const DK2ML_PluginInfo* info)
{
    { LARGE_INTEGER q; QueryPerformanceCounter(&q); g_rng ^= (uint32_t)q.QuadPart ^ (uint32_t)(q.QuadPart >> 32) ^ GetTickCount() * 2654435761u; frand(); }
    if (!opfx_claim(a, "liller.overpressure.part.doors")) return 0;   /* one copy: this mod or OVERPRESSURE AIO */
    (void)info; api = a;
    settings_load(); settings_menu();
    /* code check B1: without the line-of-sight lock nothing keeps our rays and shape moves off the game's sight
     * thread (the 12-08 PhysX crashes), so a missing lock turns the whole mod off, before any other hook */
    { void* fu = api->ResolveSymbol("FieldOfView_Server::Update");
      if (!fu || api->CreateSafeHook(fu, fov_lock_pre, fov_lock_post, NULL) != DK2ML_OK || api->EnableHook(fu) != DK2ML_OK) { api->Log("off: FieldOfView_Server::Update not hooked, so rays could race the game's line-of-sight thread"); return 0; } }
    o_id = api->GetFieldOffset("Entity_Common", "m_id"); o_origin = api->GetFieldOffset("Entity_Common", "m_origin");
    o_left = api->GetFieldOffset("Entity_Common", "m_left"); o_up = api->GetFieldOffset("Entity_Common", "m_up");
    o_fwd = api->GetFieldOffset("Entity_Common", "m_forward"); o_scale = api->GetFieldOffset("Entity_Common", "m_scale");
    o_min = api->GetFieldOffset("Entity_Common", "m_min"); o_max = api->GetFieldOffset("Entity_Common", "m_max");
    o_health = api->GetFieldOffset("Entity_Common", "m_health"); o_gcCol = api->GetFieldOffset("GameCommon", "m_pCollisionWorld");
    o_srcOrigin = api->GetFieldOffset("Entity_Client", "m_sourceOrigin"); o_dstOrigin = api->GetFieldOffset("Entity_Client", "m_targetOrigin");
    o_srcRot = api->GetFieldOffset("Entity_Client", "m_sourceRotation"); o_dstRot = api->GetFieldOffset("Entity_Client", "m_targetRotation");
    o_moved = api->GetFieldOffset("Entity_Client", "m_bEntityMightHaveMoved");
    o_dmgAmount = api->GetFieldOffset("Entity_Common::Damage", "damage"); o_dmgType = api->GetFieldOffset("Entity_Common::Damage", "type");
    o_dmgWeapon = api->GetFieldOffset("Entity_Common::Damage", "pWeapon"); o_dmgOwner = api->GetFieldOffset("Entity_Common::Damage", "pOwner");
    o_dmgFrom = api->GetFieldOffset("Entity_Common::Damage", "fromPos"); o_dmgHit = api->GetFieldOffset("Entity_Common::Damage", "hitPos");
    o_eqType = api->GetFieldOffset("Equipment_Template", "type");
    o_rpOrigin = api->GetFieldOffset("CollisionWorld::sRaycastParams", "origin"); o_rpDir = api->GetFieldOffset("CollisionWorld::sRaycastParams", "unitDir");
    o_rpDist = api->GetFieldOffset("CollisionWorld::sRaycastParams", "distance"); o_rpFlags = api->GetFieldOffset("CollisionWorld::sRaycastParams", "flags");
    o_rpIgnore = api->GetFieldOffset("CollisionWorld::sRaycastParams", "ignoreEntity");
    o_rrDist = api->GetFieldOffset("CollisionWorld::sRaycastResult", "distance"); o_rrNormal = api->GetFieldOffset("CollisionWorld::sRaycastResult", "normal");
    o_rrOverlap = api->GetFieldOffset("CollisionWorld::sRaycastResult", "hadInitialOverlap");
    sz_rp = api->GetTypeSize("CollisionWorld::sRaycastParams"); sz_rr = api->GetTypeSize("CollisionWorld::sRaycastResult");
    int64_t solid = 0; bool enumOk = api->GetEnumValue("eCollisionFlags", "COL_SOLID", &solid) == DK2ML_OK && solid; g_solid = (uint32_t)solid;
    if (api->GetEnumValue("eDamageType", "DAMAGE_EXPLOSIVE", &g_dmgExplosive) != DK2ML_OK) g_dmgExplosive = 2;
    if (api->GetEnumValue("eDamageType", "DAMAGE_BULLET", &g_dmgBullet) != DK2ML_OK) g_dmgBullet = 0;
    if (api->GetEnumValue("EquipmentType::eType", "EXPLOSIVE_CHARGE", &g_eqCharge) != DK2ML_OK) g_eqCharge = 5;
    g_gameClient = (void**)api->ResolveSymbol("g_pGameClient");
    g_raycast = (RaycastFn)api->ResolveSymbol("?RaycastClosestHit@CollisionWorld@@QEBA_NAEBUsRaycastParams@1@AEAUsRaycastResult@1@@Z");
    g_raycastRaw = g_raycast; if (g_raycast) g_raycast = locked_raycast;
    o_mpList = api->GetFieldOffset("ModifiableParamsList", "params"); o_mpVal = api->GetFieldOffset("ModifiableParamsList::sValue", "val");
    sz_mp = api->GetTypeSize("ModifiableParamsList::sValue");
    if (o_mpList < 0 || o_mpVal != 36 || sz_mp != 40 || api->GetTypeSize("StaticString<32>") != 36) {
        api->Log("a charge's force not found (list %d, value %d, %u bytes): every charge throws a door like a Breaching Charge", o_mpList, o_mpVal, sz_mp); o_mpList = -1;
    }
    g_quatToM3 = (QuatToM3Fn)api->ResolveSymbol("?GetAsMatrix@Quat@@QEBAXAEAVMatrix3@@@Z");
    g_setTransformRaw = (SetTransformRawFn)api->ResolveSymbol("?SetTransformRaw@Entity_Common@@AEAAXAEBVVector3@@AEBVMatrix3@@M@Z");
    const int32_t need[] = { o_id, o_origin, o_left, o_up, o_fwd, o_scale, o_min, o_max, o_health, o_gcCol, o_srcOrigin, o_dstOrigin, o_srcRot, o_dstRot,
                             o_dmgAmount, o_dmgType, o_dmgWeapon, o_dmgOwner, o_dmgFrom, o_dmgHit, o_eqType,
                             o_rpOrigin, o_rpDir, o_rpDist, o_rpFlags, o_rpIgnore, o_rrDist, o_rrNormal };
    int missing = -1; for (int i = 0; i < (int)(sizeof need / sizeof need[0]); i++) if (need[i] < 0) { missing = i; break; }
    if (missing >= 0 || !enumOk || !sz_rp || sz_rp > 256 || !sz_rr || sz_rr > 256 || !g_gameClient || !g_raycast || !g_quatToM3 || !g_setTransformRaw ||
        api->GetTypeSize("Matrix3") > 64) {
        api->Log("off: missing field #%d, COL_SOLID %d, sizes %u %u, symbols %p %p %p %p", missing, (int)enumOk, sz_rp, sz_rr, (void*)g_gameClient, (void*)g_raycast, (void*)g_quatToM3, (void*)g_setTransformRaw);
        return 0;
    }
    if (!hook("Door_Server::TakeDamage", take_damage_pre, take_damage_post)) return 0;
    g_doorList = (unsigned char*)api->ResolveSymbol("Door_Client::typeList");
    if (!g_doorList) { api->Log("off: Door_Client::typeList not found"); return 0; }
    if (!hook("Human_Client::Update", human_update_pre, NULL)) return 0;
    hook("Door_Client::Update", client_update_pre, client_update_post, (void*)1);
    hook("Door_Client::Net_SerializeStateRead", client_update_pre, client_update_post);
    if (api->GetEnumValue("eDoorOpenMethod", "DOOR_OPEN_BY_KICK", &g_byKick) != DK2ML_OK) g_byKick = 1;
    if (api->GetEnumValue("eDoorOpenMethod", "DOOR_OPEN_BY_HAND", &g_byHand) != DK2ML_OK) g_byHand = 0;
    if (api->GetEnumValue("Door_Server::EDoorState", "DOOR_STATE_CLOSED", &g_stateClosed) != DK2ML_OK) g_stateClosed = 1;
    g_humansS = (unsigned char*)api->ResolveSymbol("Human_Server::typeList"); if (!g_humansS) api->Log("Human_Server::typeList not found: nobody pushes doors");
    o_doorTimer = api->GetFieldOffset("Door_Server", "m_doorTimer"); o_doorTime = api->GetFieldOffset("Door_Server", "m_doorOpenCloseTime");
    o_startAngle = api->GetFieldOffset("Door_Server", "m_fStartAngle"); o_doorState = api->GetFieldOffset("Door_Server", "m_eDoorState"); o_canClose = api->GetFieldOffset("Door_Server", "m_canBeClosed");
    if (api->GetEnumValue("Door_Server::EDoorState", "DOOR_STATE_CLOSING", &g_stateClosing) != DK2ML_OK) g_stateClosing = 3;
    if (api->GetEnumValue("Door_Server::EDoorState", "DOOR_STATE_OPEN", &g_stateOpen) != DK2ML_OK) g_stateOpen = 0;
    o_curAngle = api->GetFieldOffset("Door_Server", "m_fCurrentAngle"); o_tgtAngle = api->GetFieldOffset("Door_Server", "m_fTargetAngle");
    o_initPos = api->GetFieldOffset("Door_Server", "m_initialPos"); o_initOri = api->GetFieldOffset("Door_Server", "m_initialOrientation");
    g_doorTf = (DoorTfFn)api->ResolveSymbol("?GetNormalDoorTf@Door_Server@@AEBAXMAEAVMatrix@@@Z"); g_ortho = (OrthoFn)api->ResolveSymbol("?OrthoNormalizeInPlace@Matrix3@@QEAAXXZ");
    if (api->GetTypeSize("Matrix") != 64 || api->GetTypeSize("Matrix3") != 36) { api->Log("Matrix sizes %u %u: kicked doors use the hinge-edge turn", api->GetTypeSize("Matrix"), api->GetTypeSize("Matrix3")); g_doorTf = NULL; }
    else if (!g_doorTf || !g_ortho || o_initPos < 0 || o_initOri < 0) api->Log("the game's door pose not found: kicked doors use the hinge-edge turn");
    g_updPathData = (EntIntFn)api->ResolveSymbol("?UpdatePathfindingData@Entity_Common@@IEAAXH@Z");
    g_setTransform = (SetTransformRawFn)api->ResolveSymbol("?SetTransform@Entity_Common@@QEAAXAEBVVector3@@AEBVMatrix3@@M@Z");
    g_cmdStun = (CmdStunFn)api->ResolveSymbol("?CmdStun@Human_Server@@QEAAXH@Z");
    o_humanType = api->GetFieldOffset("Human_Server", "m_humanType");
    if (api->GetEnumValue("eHumanType", "HUMAN_GOODGUY", &g_goodguy) != DK2ML_OK) { g_goodguy = 0; o_humanType = -1; }
    if (!g_cmdStun || o_humanType < 0) api->Log("thrown doors won't stun: CmdStun %p, m_humanType %d", (void*)g_cmdStun, o_humanType);
    bool fovOk = true;   /* hooked at the start of init, or the mod is off */
    {   /* the door's "moved" call: Entity_Common::UpdateFOVData, used only if Door_Server's vtable slot 11 still holds it */
        void* fn = api->ResolveSymbol("Entity_Common::UpdateFOVData"); void** vt = (void**)api->ResolveSymbol("??_7Door_Server@@6B@");
        if (fn && vt && vt[0x58 / 8] == fn) g_fovData = (FovDataFn)fn;
        else api->Log("kicked doors won't tell line of sight they moved: UpdateFOVData %p, vtable %p", fn, (void*)vt);
    }
    if (o_doorTimer < 0 || o_curAngle < 0 || o_tgtAngle < 0 || !g_updPathData || !g_setTransform || !fovOk)
        api->Log("kicked doors won't bounce: missing timer %d angles %d %d, functions %p %p, line-of-sight lock %d", o_doorTimer, o_curAngle, o_tgtAngle, (void*)g_updPathData, (void*)g_setTransform, (int)fovOk);
    else if (!hook("Door_Server::Open", open_pre, open_post) || !hook("Door_Server::Update", server_update_pre, server_update_post)) api->Log("kicked doors won't bounce");
    engaged_init();
    /* 0.5.0: doors broken in half */
    g_setShapeFlags = (SetShapeFlagsFn)api->ResolveSymbol("SetEntityShapesFilterFlags");
    g_gameServer = (void**)api->ResolveSymbol("g_pGameServer");
    o_colIdx = api->GetFieldOffset("Entity_Common", "m_collisionEntityIndex"); o_cwPool = api->GetFieldOffset("sCollisionWorldImpl", "entityPool");
    o_ceUser = api->GetFieldOffset("sCollisionEntityImpl", "pUserEntity"); o_ceFlags = api->GetFieldOffset("sCollisionEntityImpl", "userFlags");
    sz_ce = api->GetTypeSize("sCollisionEntityImpl"); o_locked = api->GetFieldOffset("Door_Server", "m_bLocked");
    { int64_t vb = 0; if (api->GetEnumValue("eCollisionFlags", "COL_VISION_BLOCK", &vb) == DK2ML_OK) g_visionBlock = (uint32_t)vb; }
    g_halfOk = g_setShapeFlags && o_colIdx >= 0 && o_cwPool >= 0 && o_ceUser >= 0 && o_ceFlags >= 0 && sz_ce >= 24 && sz_ce <= 256 && g_visionBlock && o_gcCol >= 0;
    if (!g_halfOk) api->Log("doors won't break in half (they break apart instead): SetEntityShapesFilterFlags %p, offsets %d %d %d %d, size %u, COL_VISION_BLOCK %u", (void*)g_setShapeFlags, o_colIdx, o_cwPool, o_ceUser, o_ceFlags, sz_ce, g_visionBlock);
    else if (!g_gameServer) api->Log("broken doors: no g_pGameServer: only the client's collision is made see-through");
    o_rrPos = api->GetFieldOffset("CollisionWorld::sRaycastResult", "position"); o_rrEnt = api->GetFieldOffset("CollisionWorld::sRaycastResult", "pEntity");
    o_rrBlock = api->GetFieldOffset("CollisionWorld::sRaycastResult", "bBlocking");
    g_rayMulti = (RayMultiFn)api->ResolveSymbol("?RaycastMultipleHitsBounded@CollisionWorld@@QEBAHAEBUsRaycastParams@1@PEAUsRaycastResult@1@I@Z");
    if (g_halfOk && (!g_rayMulti || o_rrPos < 0 || o_rrEnt < 0 || !hook("?RaycastMultipleHitsBounded@CollisionWorld@@QEBAHAEBUsRaycastParams@1@PEAUsRaycastResult@1@I@Z", ray_multi_pre, ray_multi_post, NULL)))
        api->Log("broken doors: rounds won't pass over their missing top halves (RaycastMultipleHitsBounded %p, offsets %d %d)", (void*)g_rayMulti, o_rrPos, o_rrEnt);
    { int64_t mb = 0; if (api->GetEnumValue("eCollisionFlags", "COL_MOVEMENT_BLOCK", &mb) == DK2ML_OK) g_moveBlock = (uint32_t)mb; }
    if (g_halfOk && (!g_moveBlock || !g_raycastRaw || !hook("?RaycastClosestHit@CollisionWorld@@QEBA_NAEBUsRaycastParams@1@AEAUsRaycastResult@1@@Z", ray_closest_pre, ray_closest_post, NULL)))
        api->Log("broken doors: the AI won't shoot over their missing top halves (COL_MOVEMENT_BLOCK %u, RaycastClosestHit %p)", g_moveBlock, (void*)g_raycastRaw);
    if (api->PublishInterface(OPFX_DOOR_HALF_IFACE, 1, &g_halfIface) != DK2ML_OK) api->Log("doors broken in half not shared: their top halves won't be cut away");
    if (api->PublishInterface(OPFX_DOOR_TOUCH_IFACE, 1, &g_touchIface) != DK2ML_OK) api->Log("who touches loose doors not shared: OVERPRESSURE Misc's hand on doors stays off");   /* 2026-12-13 */
    g_playSound = (PlaySoundFn)api->ResolveSymbol("?PlaySoundOnClient@Entity_Server@@QEBAXII@Z");
    o_tplS = api->GetFieldOffset("Entity_Common", "m_pTemplate"); o_sfxClose = api->GetFieldOffset("Door_Template", "sfxClose");
    LOGV("close sound: play %p, template %d, sfxClose %d", (void*)g_playSound, o_tplS, o_sfxClose);
    {   /* 0.3.0: Open to an angle, and Open on a loose door */
        g_doorListS = (unsigned char*)api->ResolveSymbol("Door_Server::typeList");
        if (api->GetEnumValue("eActionType", "ACTION_DOOR_OPEN", &g_actOpen) != DK2ML_OK) g_actOpen = 21;
        if (api->GetEnumValue("eActionType", "ACTION_DOOR_KICK", &g_actKick) != DK2ML_OK) g_actKick = 20;
        if (api->GetEnumValue("eActionType", "ACTION_DOOR_CLOSE", &g_actClose) != DK2ML_OK) g_actClose = 22;
        o_wpAction = api->GetFieldOffset("ActionWP_Client", "m_action"); o_wpSlider = api->GetFieldOffset("ActionWP_Client", "m_pSpyCameraSlider");
        o_swAction = api->GetFieldOffset("ActionWP_Server", "m_action");
        o_actType = api->GetFieldOffset("sActionWP", "type"); o_actTarget = api->GetFieldOffset("sActionWP", "targetId");
        o_actDir = api->GetFieldOffset("sActionWP", "direction"); o_actV2 = api->GetFieldOffset("sActionWP", "v2");
        o_actOrigin = api->GetFieldOffset("sActionWP", "origin"); o_actGocode = api->GetFieldOffset("sActionWP", "gocode");
        o_tplOpenAngle = api->GetFieldOffset("Door_Template", "openAngle"); o_tplOpenTime = api->GetFieldOffset("Door_Template", "openCloseTime");
        o_doorOpenAngle = api->GetFieldOffset("Door_Server", "m_openAngle"); o_guiRoot = api->GetFieldOffset("GUIManager", "m_pRoot");
        o_itemAcceptInput = api->GetFieldOffset("GUI::Item", "m_bAcceptInput");
        g_findChild = (FindChildFn)api->ResolveSymbol("?FindChild@Item@GUI@@QEAAPEAV12@PEBD@Z");
        g_addChild = (AddChildFn)api->ResolveSymbol("?AddChild@Item@GUI@@QEAAXPEAV12@@Z");
        g_setUserData = (SetUserDataFn)api->ResolveSymbol("?SetUserData@Item@GUI@@UEAAXAEBUsUserData@2@_N@Z");
        g_itemShow = (ItemFn)api->ResolveSymbol("?Show@Item@GUI@@UEAAXXZ");
        o_slStart = api->GetFieldOffset("GUI::Slider", "m_start"); o_slEnd = api->GetFieldOffset("GUI::Slider", "m_end");
        o_slBack = api->GetFieldOffset("GUI::Slider", "m_pBackground"); o_imgRO = api->GetFieldOffset("GUI::StaticImage", "m_renderObject");
        o_roFlags = api->GetFieldOffset("RenderObject2D", "flags"); o_roFwd = api->GetFieldOffset("RenderObject2D", "forward");
        o_roRight = api->GetFieldOffset("RenderObject2D", "right"); o_roUpdate = api->GetFieldOffset("RenderObject2D", "bNeedsUpdate");
        g_sliderSet = (SliderSetFn)api->ResolveSymbol("?SetValue@Slider@GUI@@QEAAXM@Z");
        g_sliderGet = (SliderGetFn)api->ResolveSymbol("?GetValue@Slider@GUI@@QEBAMXZ");
        g_wpCanCtrl = (WpBoolFn)api->ResolveSymbol("?Net_CanLocalClientControl@ActionWP_Client@@QEBA_NXZ");
        g_wpSend = (WpFn)api->ResolveSymbol("?Net_SendUpdateToServer@ActionWP_Client@@IEAAXXZ");
        g_guiMgr = (void**)api->ResolveSymbol("g_pGUIManager"); g_wpPotential = (void**)api->ResolveSymbol("?s_potential@ActionWP_Client@@2PEAV1@EA");
        bool fieldsOk = o_actType >= 0 && o_actTarget >= 0 && o_actV2 >= 0 && o_actGocode >= 0 && o_tplS >= 0 && o_tplOpenAngle >= 0 && g_doorListS
                        && api->GetTypeSize("sActionWP") >= 0x2C;
        bool serverOk = fieldsOk && o_swAction >= 0 && o_doorState >= 0 && o_tgtAngle >= 0;
        bool dialOk = fieldsOk && o_wpAction >= 0 && o_wpSlider >= 0 && o_actDir >= 0 && o_actOrigin >= 0 && o_guiRoot >= 0 && g_findChild && g_addChild &&
                      g_setUserData && g_itemShow && o_slStart >= 0 && o_slEnd >= 0 && o_slBack >= 0 && o_imgRO >= 0 && o_roFlags >= 0 && o_roFwd >= 0 && o_roRight >= 0 && o_roUpdate >= 0 && g_sliderSet && g_sliderGet && g_wpCanCtrl && g_wpSend && g_guiMgr && g_doorTf && g_ortho;
        if (!serverOk) api->Log("Open orders: no angles, no loose doors (fields %d, server %d %d %d)", (int)fieldsOk, o_swAction, o_doorState, o_tgtAngle);
        else {
            if (!hook("?ActionDoorOpen@ActionWP_Server@@IEAA_NXZ", action_open_pre, NULL)) api->Log("Open orders: no angles, no loose doors");
            if (!hook("?GetDefaultAction@ActionWP_Client@@SAXPEBVHuman_Client@@PEBVEntity_Client@@AEBVVector3@@AEAW4eActionType@@AEAW4eType@Inventory@@AEAV4@5AEA_N@Z",
                      default_action_pre, default_action_post)) api->Log("loose doors: Open not offered");
            if (!dialOk) api->Log("Open orders: no dial (a GUI or order piece of this game build not found)");
            else if (!hook("?Update@ActionWP_Client@@UEAAXH@Z", wp_update_pre, wp_update_post)) api->Log("Open orders: no dial");
            else if (o_slBtn = api->GetFieldOffset("GUI::Slider", "m_pButton"), o_btnFocus = api->GetFieldOffset("GUI::Button", "m_hasFocus"),
                     o_itemGlobal = api->GetFieldOffset("GUI::Item", "m_globalOrigin"),
                     g_dialDrag = o_slBtn >= 0 && o_btnFocus >= 0 && o_itemGlobal >= 0 && o_itemAcceptInput >= 0 && hook("?OnCursorMove@Slider@GUI@@UEAAXVVector2@@@Z", slider_move_pre, NULL),
                     !(g_dialWaits = hook("?OnCursorUp@Slider@GUI@@UEAAXVVector2@@@Z", slider_up_pre, NULL))) api->Log("Open orders: the dial can't be let go of, so Open orders don't wait for it");
            else {   /* 0.3.3: the confirm button */
                if (!hook("?CmdQueueDoorOpen@Human_Server@@QEAAXPEAVDoor_Server@@_N@Z", queue_open_pre, NULL)) api->Log("open dial: troopers may play the opening animation while the dial is up");
                o_cmdTarget = api->GetFieldOffset("Human_Server::sCommand", "target"); o_cmdV1 = api->GetFieldOffset("Human_Server::sCommand", "v1");
                if (o_cmdTarget < 0 || o_cmdV1 < 0 || !hook("?ProcessCmdDoorOpenClose@Human_Server@@AEAA_NAEAUsCommand@1@@Z", cmd_open_pre, NULL)) api->Log("open dial: a trooper's own door command may open the door while the dial is up");
                g_btnTex = (BtnTexFn)api->ResolveSymbol("?SetTexture@Button@GUI@@QEAAXW4eButtonState@12@I@Z");
                g_texLoad = (TexLoadFn)api->ResolveSymbol("?Load@TextureManagerImpl@@UEAAIPEBD_N@Z");
                g_texMgrP = (void**)api->ResolveSymbol("g_textureManager");
                g_deleteItem = (DeleteItemFn)api->ResolveSymbol("?DeleteItem@GUIManager@@QEAAXPEAVItem@GUI@@@Z");
                g_setOrigin = (SetOriginFn)api->ResolveSymbol("?SetLocalOrigin@Item@GUI@@QEAAXVVector2@@@Z");
                g_mapToGui = (MapToGuiFn)api->ResolveSymbol("?ConvertMapToGUICoords@GameGUI@@QEBA?AVVector2@@AEBVVector3@@@Z");
                g_gameGuiP = (void**)api->ResolveSymbol("g_pGameGUI");
                g_anyMenu = (GuiBoolFn)api->ResolveSymbol("?IsAnyMenuOpened@GameGUI@@QEBA_NXZ");
                g_wpRemoveVis = (WpVisFn)api->ResolveSymbol("?RemoveVisuals@ActionWP_Client@@IEAAXXZ");
                g_wpUpdateVis = (WpVisFn)api->ResolveSymbol("?UpdateVisuals@ActionWP_Client@@IEAAXXZ");
                if (!g_wpRemoveVis || !g_wpUpdateVis) api->Log("open dial: ActionWP_Client::RemoveVisuals/UpdateVisuals not found: a spy camera order changed to Open may keep its slider");
                g_rendererP = (void**)api->ResolveSymbol("g_pRenderer");
                if (!g_anyMenu || !g_rendererP) api->Log("open dial: GameGUI::IsAnyMenuOpened or g_pRenderer not found: the dial is shown under menus too");
                if (!g_mapToGui || !g_gameGuiP) api->Log("open dial: stays on the waypoint (ConvertMapToGUICoords %p, g_pGameGUI %p)", (void*)g_mapToGui, (void*)g_gameGuiP);
                g_setVisible = (SetVisibleFn)api->ResolveSymbol("?SetVisible@Item@GUI@@UEAAX_N@Z");
                o_itemOrigin = api->GetFieldOffset("GUI::Item", "m_localOrigin"); o_itemHidden = api->GetFieldOffset("GUI::Item", "m_hidden");
                o_btnRO = api->GetFieldOffset("GUI::Button", "m_renderObjects"); o_roScale = api->GetFieldOffset("RenderObject2D", "scale");
                o_itemSize = api->GetFieldOffset("GUI::Item", "m_size");
                sz_ro = api->GetTypeSize("RenderObject2D");
                if (api->GetEnumValue("GUI::Item::eItemEventType", "EVENT_CLICK", &g_evClick) != DK2ML_OK) g_evClick = 2;
                g_buttonOk = g_btnTex && g_texLoad && g_texMgrP && g_deleteItem && g_setOrigin && g_setVisible && o_itemOrigin >= 0 && o_itemHidden >= 0 &&
                             hook("?RemoveVisuals@ActionWP_Client@@IEAAXXZ", remove_visuals_pre, NULL) &&
                             hook("?ExecuteOnEvent@Item@GUI@@IEAAXW4eItemEventType@12@VVector2@@@Z", item_event_pre, NULL);
                if (!g_buttonOk) api->Log("open dial: no confirm button (a GUI piece not found): letting go of the dial confirms");
                g_rcEvClick = (int)g_evClick;
                g_execEvent = (ExecEventFn)api->ResolveSymbol("?ExecuteOnEvent@Item@GUI@@IEAAXW4eItemEventType@12@VVector2@@@Z");
                if (!g_execEvent || !hook("GUI::Button::OnCursorDown", button_down_pre, NULL) ||
                    !hook("?OnChangeAction@ActionWP_Client@@QEAAXW4eActionType@@W4eType@Inventory@@I@Z", change_action_pre, change_action_post)) {
                    g_execEvent = NULL; api->Log("open dial: no right-click on the ring menu: every Open order has the dial");
                } else api->Log("open dial: right-click Open in the ring menu for the dial; left-click opens the door the game's way");
            }
        }
    }
    api->Subscribe(DK2ML_EVENT_FRAME, on_frame, NULL);
    api->Subscribe(DK2ML_EVENT_MAP_LOADED, on_map, NULL);
    /* 0.2.4: thrown doors in replays */
    g_clientPtr = (void**)api->ResolveSymbol("g_pGameClient"); o_gameTime = api->GetFieldOffset("GameCommon", "m_gameTime");
    if (api->structSize > offsetof(DK2ML_API, AddReplayData) && api->AddReplayData && g_clientPtr && o_gameTime >= 0) {
        DK2ML_ReplayData rd = {}; rd.structSize = sizeof rd; rd.key = "liller.overpressure.doors"; rd.save = rp_save; rd.load = rp_load;
        if (api->AddReplayData(&rd) != DK2ML_OK) api->Log("replays: thrown doors not kept (replay data refused)");
    } else api->Log("replays: thrown doors not kept (no replay data in this loader, or no game clock)");
    api->Log("door physics ready (DAMAGE_EXPLOSIVE %d, EXPLOSIVE_CHARGE %d)", (int)g_dmgExplosive, (int)g_eqCharge);
    return 0;   /* 0 = loaded */
}
