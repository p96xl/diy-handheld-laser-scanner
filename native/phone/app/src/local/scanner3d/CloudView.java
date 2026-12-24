package local.scanner3d;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.opengl.Matrix;
import android.view.MotionEvent;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.ArrayList;
import java.util.List;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Point cloud on the GPU (OpenGL ES 2), z up. Drawn only when something changed (battery). One finger turns, two fingers
 * zoom and pan. Points can be appended and recoloured in place: a live scan only uploads what's new.
 */
public class CloudView extends GLSurfaceView implements GLSurfaceView.Renderer {
    // CPU copy of the cloud (positions as floats, colours as bytes) + what still has to go to the GPU
    float[] pos = new float[3 * 65536]; byte[] col = new byte[3 * 65536]; int n = 0, uploaded = 0; boolean full = true; final List<Integer> recol = new ArrayList<>();
    float[] lines = new float[0]; float pointMm = 1.6f; volatile int freshFrom = Integer.MAX_VALUE;       // points from freshFrom on: drawn again, bright (the newest surface)
    public void setFresh(int from) { if (from != freshFrom) { freshFrom = from; requestRender(); } }
    // orbit camera
    float tx, ty, tz, dist = 600, yaw = -0.9f, pitch = 0.6f; final float[] proj = new float[16], view = new float[16], mvp = new float[16];
    int prog, uMvp, uSize, uScale, uGlow, aPos, aCol, lineProg, lMvp, lPos, vboPos = 0, vboCol = 0, cap = 0, w = 1, h = 1;

    public CloudView(Context c) { super(c); setEGLContextClientVersion(2); setRenderer(this); setRenderMode(RENDERMODE_WHEN_DIRTY); }

    // ---- data (any thread)
    public synchronized void clear() { n = 0; uploaded = 0; full = true; recol.clear(); requestRender(); }
    public synchronized void add(float[] xyz, int k, byte r, byte g, byte b) {
        grow(n + k); System.arraycopy(xyz, 0, pos, 3 * n, 3 * k); for (int i = n; i < n + k; i++) { col[3 * i] = r; col[3 * i + 1] = g; col[3 * i + 2] = b; } n += k; requestRender(); }
    public synchronized void set(float[] xyz, byte[] rgb, int k) { pos = xyz; col = rgb; n = k; uploaded = 0; full = true; recol.clear(); requestRender(); }
    public synchronized void colour(int i, byte r, byte g, byte b) { if (i >= n) return; col[3 * i] = r; col[3 * i + 1] = g; col[3 * i + 2] = b; if (i < uploaded) recol.add(i); requestRender(); }
    public synchronized void setColours(byte[] rgb) { col = rgb; full = true; requestRender(); }
    public void setLines(float[] l) { lines = l; requestRender(); }
    public void setPointMm(float mm) { pointMm = mm; requestRender(); }
    void grow(int need) { if (3 * need <= pos.length) return; int c = pos.length / 3; while (c < need) c *= 2; float[] p = new float[3 * c]; System.arraycopy(pos, 0, p, 0, 3 * n); pos = p; byte[] q = new byte[3 * c]; System.arraycopy(col, 0, q, 0, 3 * n); col = q; full = true; }

    // ---- camera
    public void lookAt(float x, float y, float z, float d) { tx = x; ty = y; tz = z; dist = d; yaw = -0.9f; pitch = 0.6f; requestRender(); }
    /** Frame a sphere of radius r around (x,y,z), whichever way the screen is narrower (portrait: sideways). */
    public void fit(float x, float y, float z, float r) { float asp = getWidth() > 0 && getHeight() > 0 ? (float) getWidth() / getHeight() : 0.5f; double half = Math.atan(Math.tan(Math.toRadians(22.5)) * Math.min(1, asp)); lookAt(x, y, z, (float) (r / Math.sin(half)) * 1.05f); }
    public void follow(float x, float y, float z, float k) { tx += k * (x - tx); ty += k * (y - ty); tz += k * (z - tz); requestRender(); }
    float lx, ly, ld; int mode;
    @Override public boolean onTouchEvent(MotionEvent e) {
        int a = e.getActionMasked();
        if (e.getPointerCount() == 1) {
            if (a == MotionEvent.ACTION_DOWN || mode != 1) { lx = e.getX(); ly = e.getY(); mode = 1; return true; }
            yaw -= (e.getX() - lx) * 0.008f; pitch = Math.max(-1.5f, Math.min(1.5f, pitch + (e.getY() - ly) * 0.008f)); lx = e.getX(); ly = e.getY();
        } else {
            float cx = (e.getX(0) + e.getX(1)) / 2, cy = (e.getY(0) + e.getY(1)) / 2, d = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1));
            if (mode != 2 || a == MotionEvent.ACTION_POINTER_DOWN) { lx = cx; ly = cy; ld = d; mode = 2; return true; }
            if (d > 10 && ld > 10) dist = Math.max(20, Math.min(20000, dist * ld / d));
            float s = dist / h * 1.2f, dx = (cx - lx) * s, dy = (cy - ly) * s;                       // pan in the view plane
            float rx = (float) -Math.sin(yaw), ry = (float) Math.cos(yaw);                            // camera right
            tx -= dx * rx; ty -= dx * ry; tz += dy * (float) Math.cos(pitch); lx = cx; ly = cy; ld = d;
        }
        if (a == MotionEvent.ACTION_UP || a == MotionEvent.ACTION_CANCEL) mode = 0;
        requestRender(); return true;
    }

    // ---- GL thread
    static final String VS = "uniform mat4 uMvp; uniform float uSize, uScale, uGlow; attribute vec3 aPos; attribute vec3 aCol; varying vec3 vCol;"
        + "void main(){ vec4 p = uMvp * vec4(aPos, 1.0); gl_Position = p; gl_PointSize = clamp(uSize * uScale / p.w * (1.0 + 0.9 * uGlow), 1.5, 32.0); vCol = mix(aCol, vec3(0.55, 0.95, 1.0), uGlow); }";
    static final String FS = "precision mediump float; varying vec3 vCol; void main(){ gl_FragColor = vec4(vCol, 1.0); }";
    static final String LVS = "uniform mat4 uMvp; attribute vec3 aPos; void main(){ gl_Position = uMvp * vec4(aPos, 1.0); }";
    static final String LFS = "precision mediump float; void main(){ gl_FragColor = vec4(0.42, 0.71, 1.0, 1.0); }";
    static int shader(int t, String s) { int x = GLES20.glCreateShader(t); GLES20.glShaderSource(x, s); GLES20.glCompileShader(x); return x; }
    static int program(String v, String f) { int p = GLES20.glCreateProgram(); GLES20.glAttachShader(p, shader(GLES20.GL_VERTEX_SHADER, v)); GLES20.glAttachShader(p, shader(GLES20.GL_FRAGMENT_SHADER, f)); GLES20.glLinkProgram(p); return p; }

    @Override public void onSurfaceCreated(GL10 g, EGLConfig c) {
        GLES20.glClearColor(0.067f, 0.078f, 0.094f, 1); GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        prog = program(VS, FS); uMvp = GLES20.glGetUniformLocation(prog, "uMvp"); uSize = GLES20.glGetUniformLocation(prog, "uSize"); uScale = GLES20.glGetUniformLocation(prog, "uScale"); uGlow = GLES20.glGetUniformLocation(prog, "uGlow"); aPos = GLES20.glGetAttribLocation(prog, "aPos"); aCol = GLES20.glGetAttribLocation(prog, "aCol");
        lineProg = program(LVS, LFS); lMvp = GLES20.glGetUniformLocation(lineProg, "uMvp"); lPos = GLES20.glGetAttribLocation(lineProg, "aPos");
        int[] b = new int[2]; GLES20.glGenBuffers(2, b, 0); vboPos = b[0]; vboCol = b[1]; cap = 0; synchronized (this) { full = true; }
    }
    @Override public void onSurfaceChanged(GL10 g, int ww, int hh) { w = ww; h = hh; GLES20.glViewport(0, 0, w, h); }
    @Override public void onDrawFrame(GL10 g) {
        int count;
        synchronized (this) {                                                                         // upload only what changed
            if (full || 3 * n > cap) {
                cap = Math.max(pos.length, 3 * n);                                                     // room to grow, then the data
                GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboPos); GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, cap * 4, null, GLES20.GL_DYNAMIC_DRAW); if (n > 0) GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 0, 12 * n, fb(pos, 0, 3 * n));
                GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboCol); GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, cap, null, GLES20.GL_DYNAMIC_DRAW); if (n > 0) GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 0, 3 * n, bb(col, 0, 3 * n)); uploaded = n; full = false; recol.clear();
            } else {
                if (n > uploaded) { GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboPos); GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 12 * uploaded, 12 * (n - uploaded), fb(pos, 3 * uploaded, 3 * (n - uploaded)));
                  GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboCol); GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 3 * uploaded, 3 * (n - uploaded), bb(col, 3 * uploaded, 3 * (n - uploaded))); uploaded = n; }
                if (!recol.isEmpty()) { GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboCol); if (recol.size() > 20000) GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 0, 3 * uploaded, bb(col, 0, 3 * uploaded)); else for (int i : recol) GLES20.glBufferSubData(GLES20.GL_ARRAY_BUFFER, 3 * i, 3, bb(col, 3 * i, 3)); recol.clear(); }
            }
            count = uploaded;
        }
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        float ex = tx + dist * (float) (Math.cos(pitch) * Math.cos(yaw)), ey = ty + dist * (float) (Math.cos(pitch) * Math.sin(yaw)), ez = tz + dist * (float) Math.sin(pitch);
        Matrix.perspectiveM(proj, 0, 45, (float) w / h, dist / 500, dist * 60); Matrix.setLookAtM(view, 0, ex, ey, ez, tx, ty, tz, 0, 0, 1); Matrix.multiplyMM(mvp, 0, proj, 0, view, 0);
        if (count > 0) {
            GLES20.glUseProgram(prog); GLES20.glUniformMatrix4fv(uMvp, 1, false, mvp, 0); GLES20.glUniform1f(uSize, pointMm); GLES20.glUniform1f(uScale, h / (2 * (float) Math.tan(Math.toRadians(22.5))));
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboPos); GLES20.glEnableVertexAttribArray(aPos); GLES20.glVertexAttribPointer(aPos, 3, GLES20.GL_FLOAT, false, 12, 0);
            GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vboCol); GLES20.glEnableVertexAttribArray(aCol); GLES20.glVertexAttribPointer(aCol, 3, GLES20.GL_UNSIGNED_BYTE, true, 3, 0);
            GLES20.glUniform1f(uGlow, 0); GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
            int ff = freshFrom; if (ff < count) { GLES20.glUniform1f(uGlow, 1f); GLES20.glDepthFunc(GLES20.GL_LEQUAL); GLES20.glDrawArrays(GLES20.GL_POINTS, Math.max(0, ff), count - Math.max(0, ff)); GLES20.glDepthFunc(GLES20.GL_LESS); }
        }
        float[] l = lines; if (l.length >= 6) {
            GLES20.glUseProgram(lineProg); GLES20.glUniformMatrix4fv(lMvp, 1, false, mvp, 0); GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0); GLES20.glEnableVertexAttribArray(lPos);
            GLES20.glVertexAttribPointer(lPos, 3, GLES20.GL_FLOAT, false, 12, fb(l, 0, l.length)); GLES20.glDrawArrays(GLES20.GL_LINES, 0, l.length / 3);
        }
    }
    static FloatBuffer fb(float[] a, int off, int len) { FloatBuffer f = ByteBuffer.allocateDirect(Math.max(len, 1) * 4).order(ByteOrder.nativeOrder()).asFloatBuffer(); f.put(a, off, len).position(0); return f; }
    static ByteBuffer bb(byte[] a, int off, int len) { ByteBuffer b = ByteBuffer.allocateDirect(Math.max(len, 1)); b.put(a, off, len).position(0); return b; }
}
