"""GPU renderer (OpenGL 4.3 via headless EGL / Mesa, works on AMD without ROCm).

Same physics as render.Renderer (the CPU reference), computed differently:
  1. G-buffer pass: rasterise world position / face normal / object id from a pinhole view
     wide enough to cover the distorted lens.
  2. Shadow pass per laser: same G-buffer from the laser's point of view (thin frustum
     around its plane).
  3. Shade pass, one fragment per sub-pixel sample: take the sample's exact (distorted) ray,
     look up the triangle under it in the G-buffer and intersect the ray with that triangle's
     plane -> exact hit point, no interpolation blur on the laser line. Lighting as on the CPU.
Motion-blur sub-renders accumulate on the GPU; blur/downsample/noise stay on the CPU.
"""
import numpy as np

from .geometry import xform
from .render import Renderer
from .scene import dot_discs

GBUF_VS = """
#version 430
in vec3 in_pos; in vec3 in_nrm; in float in_id;
uniform mat3 R_cw; uniform vec3 o_w;          // world -> view (OpenCV-style axes)
uniform vec2 f; uniform vec2 c; uniform vec2 size; uniform vec2 nf;
out vec3 v_pos; flat out vec3 v_nrm; flat out float v_id;
void main() {
    vec3 p = R_cw * (in_pos - o_w);
    float z = p.z, n = nf.x, fa = nf.y;
    gl_Position = vec4(2.0 * (f.x * p.x + (c.x + 0.5) * z) / size.x - z,
                       2.0 * (f.y * p.y + (c.y + 0.5) * z) / size.y - z,
                       (z * (fa + n) - 2.0 * fa * n) / (fa - n), z);
    v_pos = in_pos; v_nrm = in_nrm; v_id = in_id;
}
"""
GBUF_FS = """
#version 430
in vec3 v_pos; flat in vec3 v_nrm; flat in float v_id;
layout(location = 0) out vec4 o_pos;
layout(location = 1) out vec4 o_nrm;
void main() { o_pos = vec4(v_pos, v_id); o_nrm = vec4(v_nrm, 0.0); }
"""

QUAD_VS = """
#version 430
in vec2 in_xy;
void main() { gl_Position = vec4(in_xy, 0.0, 1.0); }
"""

SHADE_FS = """
#version 430
#define MAXL 8
uniform sampler2D rays;                     // per-sample unit ray, camera frame
uniform sampler2D g_pos; uniform sampler2D g_nrm;
uniform vec2 g_f; uniform vec2 g_c; uniform ivec2 g_size;
uniform mat3 R_wc; uniform vec3 o_w;
uniform vec3 albedo;                        // part, table, dot(unused)
uniform vec3 led_pos[2]; uniform int self_idx;
uniform float strobe, led_diffuse, dot_fs, led_ref2, ambient, laser_peak, dot_laser_gain, weight;
uniform int n_las;
uniform vec3 l_o[MAXL]; uniform vec3 l_n[MAXL]; uniform vec3 l_d[MAXL]; uniform vec3 l_u[MAXL];
uniform float l_fan[MAXL]; uniform float l_fwhm[MAXL]; uniform float l_focus[MAXL]; uniform float l_ray[MAXL];
uniform sampler2D s_pos[MAXL]; uniform sampler2D s_nrm[MAXL];
uniform vec2 s_f[MAXL]; uniform vec2 s_c[MAXL]; uniform ivec2 s_size[MAXL];
out float o_val;

float fwhm_at(int i, float r) { float q = (r - l_focus[i]) / l_ray[i]; return l_fwhm[i] * sqrt(1.0 + q * q); }

bool lit_by(int i, vec3 p) {
    // laser frame: x = u, y = n, z = d
    vec3 v = p - l_o[i];
    vec3 q = vec3(dot(v, l_u[i]), dot(v, l_n[i]), dot(v, l_d[i]));
    if (q.z <= 0.0) return false;
    ivec2 px = ivec2(floor(s_f[i] * q.xy / q.z + s_c[i] + 0.5));
    if (any(lessThan(px, ivec2(0))) || any(greaterThanEqual(px, s_size[i]))) return true;
    vec4 sp = texelFetch(s_pos[i], px, 0);
    if (sp.w < 0.0) return true;            // nothing in the way
    vec3 sn = texelFetch(s_nrm[i], px, 0).xyz;
    float dist = length(v);
    vec3 dir = v / dist;
    float den = dot(sn, dir);
    float t = abs(den) > 1e-4 ? dot(sn, sp.xyz - l_o[i]) / den : length(sp.xyz - l_o[i]);
    return t > dist - 0.05;
}

void main() {
    ivec2 ij = ivec2(gl_FragCoord.xy);
    vec3 rc = texelFetch(rays, ij, 0).xyz;
    ivec2 g = ivec2(floor(g_f * rc.xy / rc.z + g_c + 0.5));
    if (any(lessThan(g, ivec2(0))) || any(greaterThanEqual(g, g_size))) { o_val = 0.0; return; }
    vec4 gp = texelFetch(g_pos, g, 0);
    if (gp.w < 0.0) { o_val = 0.0; return; }
    int id = int(gp.w + 0.5);
    vec3 nn = texelFetch(g_nrm, g, 0).xyz;
    vec3 d = R_wc * rc;
    float den = dot(nn, d);
    float t = abs(den) > 1e-6 ? dot(nn, gp.xyz - o_w) / den : length(gp.xyz - o_w);
    vec3 p = o_w + d * t;
    if (dot(nn, d) > 0.0) nn = -nn;
    bool in_dot = id == 2;
    float alb = id == 0 ? albedo.x : (id == 1 ? albedo.y : 1.0);

    float val = 0.0;
    for (int k = 0; k < 2; k++) {
        vec3 v = led_pos[k] - p;
        float d2 = dot(v, v);
        float cs = clamp(dot(nn, v) / sqrt(d2), 0.0, 1.0);
        float fall = led_ref2 / d2;
        if (in_dot) { if (k == self_idx) val += dot_fs * strobe * fall * sqrt(cs); }
        else val += led_diffuse * strobe * alb * fall * cs;
    }
    for (int i = 0; i < n_las; i++) {
        vec3 v = p - l_o[i];
        float s = dot(v, l_n[i]);
        float r = dot(v, l_d[i]);
        if (r <= 1.0) continue;
        float w = fwhm_at(i, r);
        float sigma = w / 2.3548;
        if (abs(s) >= 5.0 * sigma) continue;
        if (abs(degrees(atan(dot(v, l_u[i]), r))) > l_fan[i] * 0.5) continue;
        if (!lit_by(i, p)) continue;
        float cos_inc = clamp(-dot(nn, normalize(v)), 0.0, 1.0);
        float irr = laser_peak * strobe * (l_focus[i] / r) * (l_fwhm[i] / w) * cos_inc * exp(-0.5 * (s / sigma) * (s / sigma));
        val += irr * (in_dot ? dot_laser_gain : alb);
    }
    val += ambient * (in_dot ? 1.0 : alb);
    o_val = val * weight;
}
"""


class GLRenderer(Renderer):
    """Drop-in for Renderer; raises RuntimeError if no GL context is available."""

    def __init__(self, cfg, rig, scene, oversample=1.25, shadow_size=(4096, 128), shadow_halfwidth_deg=1.5):
        super().__init__(cfg, rig, scene)
        import moderngl
        try:
            self.ctx = moderngl.create_standalone_context(backend="egl", require=430)
        except Exception as e:  # noqa: BLE001
            raise RuntimeError(f"no OpenGL 4.3 context: {e}") from e
        ctx = self.ctx
        self.gpu_name = ctx.info["GL_RENDERER"]
        if len(rig.lasers) > 8:
            raise RuntimeError("GPU renderer supports up to 8 lasers")
        # ---- geometry: non-indexed triangles with flat normal + id
        meshes = [(scene.part, 0), (scene.table, 1)]
        if len(scene.dots):
            meshes.append((dot_discs(scene.dots, scene.dot_normals, scene.dot_radius), 2))
        chunks = []
        for m, gid in meshes:
            m.compute_triangle_normals()
            V = np.asarray(m.vertices, np.float32)
            F = np.asarray(m.triangles)
            N = np.asarray(m.triangle_normals, np.float32)
            N = np.nan_to_num(N)
            pos = V[F].reshape(-1, 3)
            nrm = np.repeat(N, 3, axis=0)
            ids = np.full((len(pos), 1), gid, np.float32)
            chunks.append(np.concatenate([pos, nrm, ids], 1))
        vbo = ctx.buffer(np.concatenate(chunks).astype(np.float32).tobytes())
        self.gprog = ctx.program(vertex_shader=GBUF_VS, fragment_shader=GBUF_FS)
        self.gvao = ctx.vertex_array(self.gprog, [(vbo, "3f 3f 1f", "in_pos", "in_nrm", "in_id")])
        quad = ctx.buffer(np.array([-1, -1, 1, -1, -1, 1, 1, 1], np.float32).tobytes())
        self.sprog = ctx.program(vertex_shader=QUAD_VS, fragment_shader=SHADE_FS)
        self.svao = ctx.vertex_array(self.sprog, [(quad, "2f", "in_xy")])

        # ---- per camera: ray texture, G-buffer pinhole sized to cover all rays
        self.cams = []
        for ci, cam in enumerate(rig.cams):
            r = self.rays[ci]  # (Hs*Ws, 3)
            Hs, Ws = cam.height * self.ss, cam.width * self.ss
            fp = cam.K[0, 0] * self.ss * oversample
            mx = np.max(np.abs(r[:, 0] / r[:, 2]))
            my = np.max(np.abs(r[:, 1] / r[:, 2]))
            gw, gh = int(2 * np.ceil(fp * mx) + 4), int(2 * np.ceil(fp * my) + 4)
            rtex = ctx.texture((Ws, Hs), 3, r.astype(np.float32).reshape(Hs, Ws, 3).tobytes(), dtype="f4")
            rtex.filter = (moderngl.NEAREST, moderngl.NEAREST)
            self.cams.append(dict(rtex=rtex, Ws=Ws, Hs=Hs, g=self._gbuffer(gw, gh),
                                  f=(fp, fp), c=((gw - 1) / 2, (gh - 1) / 2), size=(gw, gh),
                                  acc=ctx.framebuffer([ctx.texture((Ws, Hs), 1, dtype="f4")])))
        sw, sh = shadow_size
        fan = max(l.fan_deg for l in rig.lasers) / 2 + 2
        self.s_f = ((sw / 2 - 1) / np.tan(np.radians(fan)), (sh / 2 - 1) / np.tan(np.radians(shadow_halfwidth_deg)))
        self.s_c = ((sw - 1) / 2, (sh - 1) / 2)
        self.s_size = (sw, sh)
        self.shadow = [self._gbuffer(sw, sh) for _ in rig.lasers]

    def _gbuffer(self, w, h):
        import moderngl
        ctx = self.ctx
        tp = ctx.texture((w, h), 4, dtype="f4")
        tn = ctx.texture((w, h), 4, dtype="f4")
        for t in (tp, tn):
            t.filter = (moderngl.NEAREST, moderngl.NEAREST)
        fbo = ctx.framebuffer([tp, tn], ctx.depth_renderbuffer((w, h)))
        return dict(fbo=fbo, pos=tp, nrm=tn, w=w, h=h)

    def _draw_gbuffer(self, gb, R_cw, o, f, c, size):
        import moderngl
        ctx = self.ctx
        gb["fbo"].use()
        ctx.viewport = (0, 0, gb["w"], gb["h"])
        ctx.enable(moderngl.DEPTH_TEST)
        ctx.disable(moderngl.BLEND | moderngl.CULL_FACE)
        gb["fbo"].clear(0, 0, 0, -1.0, depth=1.0)
        p = self.gprog
        p["R_cw"].write(np.ascontiguousarray(R_cw, np.float32).T.tobytes())  # GLSL is column-major
        p["o_w"].value = tuple(map(float, o))
        p["f"].value, p["c"].value = tuple(map(float, f)), tuple(map(float, c))
        p["size"].value = tuple(map(float, size))
        p["nf"].value = (1.0, 5000.0)
        self.gvao.render()

    # ---------------------------------------------------------------- render
    def render(self, cam_idx, pose_fn, t_center, lasers, rng):
        import moderngl
        L = self.cfg["lighting"]
        strobe_s = L["strobe_ms"] * 1e-3
        n = self._substeps(pose_fn, t_center, strobe_s)
        C = self.cams[cam_idx]
        C["acc"].use()
        C["acc"].clear(0.0, 0.0, 0.0, 0.0)
        for k in range(n):
            t = t_center + strobe_s * ((k + 0.5) / n - 0.5)
            self._shade_gpu(cam_idx, pose_fn(t), lasers, 1.0 / n)
        buf = C["acc"].color_attachments[0].read()
        fs = np.frombuffer(buf, np.float32).reshape(C["Hs"], C["Ws"]).copy()
        self.ctx.disable(moderngl.BLEND)
        return self._sensor(fs, rng), n

    def _shade_gpu(self, ci, T_world_rig, lasers, weight):
        import moderngl
        ctx, L, cam, C = self.ctx, self.cfg["lighting"], self.rig.cams[ci], self.cams[ci]
        T_wc = T_world_rig @ cam.T_rig_cam
        R_wc, o = T_wc[:3, :3], T_wc[:3, 3]
        # shadow maps
        lw_all = [l.transformed(T_world_rig) for l in lasers]
        for i, lw in enumerate(lw_all):
            R_lw = np.stack([lw.u, lw.n, lw.d], 0)  # rows: world -> laser frame
            self._draw_gbuffer(self.shadow[i], R_lw, lw.origin, self.s_f, self.s_c, self.s_size)
        # camera G-buffer
        self._draw_gbuffer(C["g"], R_wc.T, o, C["f"], C["c"], C["size"])
        # shade
        C["acc"].use()
        ctx.viewport = (0, 0, C["Ws"], C["Hs"])
        ctx.disable(moderngl.DEPTH_TEST)
        ctx.enable(moderngl.BLEND)
        ctx.blend_func = moderngl.ONE, moderngl.ONE
        p = self.sprog
        unit = 0

        def bind(name, tex):
            nonlocal unit
            tex.use(location=unit)
            p[name].value = unit
            unit += 1

        bind("rays", C["rtex"])
        bind("g_pos", C["g"]["pos"])
        bind("g_nrm", C["g"]["nrm"])
        p["g_f"].value, p["g_c"].value = C["f"], C["c"]
        p["g_size"].value = C["size"]
        p["R_wc"].write(np.ascontiguousarray(R_wc, np.float32).T.tobytes())
        p["o_w"].value = tuple(map(float, o))
        a = self.scene.albedo
        p["albedo"].value = (float(a[0]), float(a[1]), 1.0)
        p["led_pos"].write(np.array([xform(T_world_rig, c.center_rig) for c in self.rig.cams], np.float32).tobytes())
        p["self_idx"].value = ci
        p["strobe"].value = float(L["strobe_ms"])
        p["led_diffuse"].value = float(L["led_diffuse_fs"])
        p["dot_fs"].value = float(L["dot_fs"])
        p["led_ref2"].value = float(L["led_ref_mm"] ** 2)
        p["ambient"].value = float(L["ambient_fs_per_ms"] * L["exposure_ms"])
        p["laser_peak"].value = float(L["laser_peak_fs"])
        p["dot_laser_gain"].value = float(L["dot_laser_gain"])
        p["weight"].value = float(weight)
        p["n_las"].value = len(lw_all)
        M = 8
        pad = lambda arr, w: np.concatenate([np.asarray(arr, np.float32).reshape(-1, w),
                                             np.zeros((M - len(arr), w), np.float32)])
        if lw_all:
            p["l_o"].write(pad([l.origin for l in lw_all], 3).tobytes())
            p["l_n"].write(pad([l.n for l in lw_all], 3).tobytes())
            p["l_d"].write(pad([l.d for l in lw_all], 3).tobytes())
            p["l_u"].write(pad([l.u for l in lw_all], 3).tobytes())
            p["l_fan"].write(pad([l.fan_deg for l in lw_all], 1).tobytes())
            p["l_fwhm"].write(pad([l.fwhm_mm for l in lw_all], 1).tobytes())
            p["l_focus"].write(pad([l.focus_mm for l in lw_all], 1).tobytes())
            p["l_ray"].write(pad([l.rayleigh_mm for l in lw_all], 1).tobytes())
            p["s_f"].write(pad([self.s_f] * len(lw_all), 2).tobytes())
            p["s_c"].write(pad([self.s_c] * len(lw_all), 2).tobytes())
            p["s_size"].write(np.concatenate([np.array([self.s_size] * len(lw_all), np.int32),
                                              np.zeros((M - len(lw_all), 2), np.int32)]).tobytes())
            units = []
            for i in range(M):
                sm = self.shadow[min(i, len(self.shadow) - 1)]
                sm["pos"].use(location=unit)
                units.append(unit)
                unit += 1
            p["s_pos"].value = units
            units = []
            for i in range(M):
                sm = self.shadow[min(i, len(self.shadow) - 1)]
                sm["nrm"].use(location=unit)
                units.append(unit)
                unit += 1
            p["s_nrm"].value = units
        self.svao.render(moderngl.TRIANGLE_STRIP)
