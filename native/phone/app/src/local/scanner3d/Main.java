package local.scanner3d;

import android.app.Activity;
import android.app.AlertDialog;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.net.LocalServerSocket;
import android.net.LocalSocket;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.ParcelFileDescriptor;
import android.provider.MediaStore;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.webkit.JavascriptInterface;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceRequest;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileDescriptor;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/**
 * Starts / stops the scanner program and shows its page. Two ways to run it:
 *  - with root: native/phone/install.sh put it in /data/local/scanner; it runs as root and opens the cameras itself.
 *  - without root: the program ships inside this app (lib/arm64-v8a/libscanner.so). Android only gives USB devices to apps
 *    the user allows, so this app asks, claims the cameras + the Arduino, starts the program as its own child and hands it
 *    the open USB devices over a local socket ("--usb-socket"). The program then streams the cameras itself.
 */
public class Main extends Activity {
    static final String URL = "http://127.0.0.1:8765/", START = "sh /data/local/scanner/start.sh", SOCK = "scanner3d.usb", PERM = "local.scanner3d.USB_PERMISSION";
    FrameLayout root; LinearLayout menu; TextView note; Button live, past, cal, modeBtn; WebView web;
    SharedPreferences prefs; String mode;                        // "auto", "root", "noroot"
    boolean rootless;                                            // how the running program was started
    Process proc; final List<UsbDeviceConnection> conns = new ArrayList<>(); final List<String> kinds = new ArrayList<>(), names = new ArrayList<>(); LocalServerSocket srv;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getSharedPreferences("s", MODE_PRIVATE); mode = prefs.getString("mode", "auto");
        root = new FrameLayout(this); root.setBackgroundColor(0xff111418); root.setFitsSystemWindows(true);
        menu = new LinearLayout(this); menu.setOrientation(LinearLayout.VERTICAL); menu.setGravity(Gravity.CENTER); int p = dp(32); menu.setPadding(p, p, p, p);
        TextView t = new TextView(this); t.setText("3D Scanner"); t.setTextSize(28); t.setTextColor(Color.WHITE); t.setGravity(Gravity.CENTER); menu.addView(t);
        note = new TextView(this); note.setTextSize(15); note.setTextColor(0xffb4bcc4); note.setGravity(Gravity.CENTER); note.setPadding(0, dp(12), 0, dp(20)); menu.addView(note);
        live = button("Scan", v -> start("")); past = button("Past scans", v -> start("library.html")); cal = button("Calibrate", v -> start("calibrate.html"));
        modeBtn = button("", v -> { mode = mode.equals("auto") ? "noroot" : mode.equals("noroot") ? "root" : "auto"; prefs.edit().putString("mode", mode).apply(); showMode(); }); modeBtn.setTextSize(14); showMode();
        root.addView(menu, new FrameLayout.LayoutParams(-1, -1)); setContentView(root);
        menu("Checking...", false);
        new Thread(() -> { boolean up = up(); runOnUiThread(() -> { if (up) page(""); else menu("", true); }); }).start();     // root program still running from before: straight back to it
    }

    void showMode() { modeBtn.setText(mode.equals("auto") ? "Mode: automatic (root if available)" : mode.equals("noroot") ? "Mode: without root" : "Mode: with root"); }
    int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }
    Button button(String label, View.OnClickListener f) {
        Button x = new Button(this); x.setText(label); x.setAllCaps(false); x.setTextSize(18); LinearLayout.LayoutParams l = new LinearLayout.LayoutParams(dp(280), dp(60)); l.topMargin = dp(10); menu.addView(x, l);
        x.setOnClickListener(f); return x;
    }
    void menu(String text, boolean on) { menu.setVisibility(View.VISIBLE); note.setText(text); live.setEnabled(on); past.setEnabled(on); cal.setEnabled(on); modeBtn.setEnabled(on); }
    void say(String s) { runOnUiThread(() -> note.setText(s)); }

    void start(String path) {
        menu("Starting...", false);
        new Thread(() -> {
            String err = "";
            if (!up()) {
                boolean useRoot = mode.equals("root") || (mode.equals("auto") && rootInstalled());
                rootless = !useRoot; err = useRoot ? su(START) : startRootless();
            }
            boolean ok = false; for (int i = 0; i < 40 && !(ok = up()); i++) try { Thread.sleep(250); } catch (InterruptedException e) { break; }
            final boolean up = ok; final String e2 = err;
            runOnUiThread(() -> { if (isDestroyed()) return; if (up) page(path); else menu("Could not start.\n" + (!e2.isEmpty() ? e2 : rootless ? "See Android/data/local.scanner3d/files/log.txt" : "Did you allow root access? Check Magisk > Superuser."), true); });
        }).start();
    }

    /** Root available AND the rooted install present (native/phone/install.sh)? */
    static boolean rootInstalled() { return su("test -x /data/local/scanner/scanner && echo yes").trim().endsWith("yes"); }

    /** Runs one command as root; its output, or the error. */
    static String su(String cmd) {
        try {
            Process p = new ProcessBuilder("su", "-c", cmd).redirectErrorStream(true).start(); p.getOutputStream().close(); InputStream in = p.getInputStream(); ByteArrayOutputStream o = new ByteArrayOutputStream(); byte[] b = new byte[2048]; int n;
            while ((n = in.read(b)) > 0 && o.size() < 4000) o.write(b, 0, n); p.waitFor(20, TimeUnit.SECONDS); return o.toString().trim();
        } catch (IOException | InterruptedException e) { return "No root access: " + e.getMessage(); }
    }

    // ------------------------------------------------------------------ without root
    String startRootless() {
        File ext = getExternalFilesDir(null), www = new File(getFilesDir(), "www"), calib = new File(ext, "calib.txt");
        try { copyAssets("www", www); } catch (IOException e) { return "Can't unpack the app's pages: " + e.getMessage(); }
        // no calib.txt yet is fine: the scanner starts uncalibrated and the Calibrate page makes one
        if (checkSelfPermission(android.Manifest.permission.CAMERA) != android.content.pm.PackageManager.PERMISSION_GRANTED) {     // Android 9+: no USB camera access without it
            say("Allow camera access (needed to use the USB cameras)"); camLatch = new CountDownLatch(1); runOnUiThread(() -> requestPermissions(new String[]{android.Manifest.permission.CAMERA}, 1));
            try { camLatch.await(90, TimeUnit.SECONDS); } catch (InterruptedException e) { }
            if (checkSelfPermission(android.Manifest.permission.CAMERA) != android.content.pm.PackageManager.PERMISSION_GRANTED) return "Camera access is needed to use the USB cameras.";
        }
        say("Looking for the cameras and the Arduino...");
        UsbManager um = (UsbManager) getSystemService(Context.USB_SERVICE); closeUsb();
        for (UsbDevice d : um.getDeviceList().values()) {
            int v = d.getVendorId(), p = d.getProductId(); String kind = v == 0x0c45 && p == 0x636d ? "cam" : v == 0x1a86 && (p == 0x7523 || p == 0x5523) ? "nano" : null; if (kind == null) continue;
            if (!um.hasPermission(d)) { say("Allow access to the " + (kind.equals("cam") ? "camera" : "Arduino") + " (tick \"always\" to skip this next time)"); if (!ask(um, d)) continue; }
            UsbDeviceConnection c = um.openDevice(d); if (c == null) continue;
            if (kind.equals("nano")) for (int i = 0; i < d.getInterfaceCount(); i++) c.claimInterface(d.getInterface(i), true);   // cameras: the program takes them from the kernel driver only while streaming, and gives them back
            conns.add(c); kinds.add(kind); names.add(d.getDeviceName());
        }
        try { srv = new LocalServerSocket(SOCK); } catch (IOException e) { return "Can't open the USB handover socket: " + e.getMessage(); }
        Thread t = new Thread(this::serveUsb); t.setDaemon(true); t.start();
        File exe = new File(getApplicationInfo().nativeLibraryDir, "libscanner.so"), scans = new File(ext, "Scans"), exports = new File(ext, "exports"); scans.mkdirs(); exports.mkdirs();
        try {
            proc = new ProcessBuilder("/system/bin/sh", "-c", "\"$0\" \"$@\"; echo \"[scanner exited: $?]\"", exe.getPath(), "--calib", calib.getPath(), "--www", www.getPath(), "--scans", scans.getPath(), "--exports", exports.getPath(), "--usb-socket", SOCK)
                .redirectErrorStream(true).redirectOutput(new File(ext, "log.txt")).start();
        } catch (IOException e) { return "Can't start the scanner program: " + e.getMessage(); }
        return "";
    }

    CountDownLatch camLatch;
    @Override public void onRequestPermissionsResult(int code, String[] perms, int[] res) { if (camLatch != null) camLatch.countDown(); }

    /** One USB permission dialog; true if allowed. */
    boolean ask(UsbManager um, UsbDevice d) {
        CountDownLatch done = new CountDownLatch(1); boolean[] ok = {false};
        BroadcastReceiver r = new BroadcastReceiver() { @Override public void onReceive(Context c, Intent i) { ok[0] = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false); done.countDown(); } };
        if (Build.VERSION.SDK_INT >= 33) registerReceiver(r, new IntentFilter(PERM), Context.RECEIVER_NOT_EXPORTED); else registerReceiver(r, new IntentFilter(PERM));
        um.requestPermission(d, PendingIntent.getBroadcast(this, 0, new Intent(PERM).setPackage(getPackageName()), PendingIntent.FLAG_MUTABLE | PendingIntent.FLAG_UPDATE_CURRENT));
        try { done.await(90, TimeUnit.SECONDS); } catch (InterruptedException e) { }
        unregisterReceiver(r); return ok[0];
    }

    /** The program asks "devices"; it gets "cam <name>" / "nano <name>" lines + "end", with the open devices attached (SCM_RIGHTS). */
    void serveUsb() {
        while (srv != null) {
            try (LocalSocket s = srv.accept()) {
                InputStream in = s.getInputStream(); int ch; while ((ch = in.read()) >= 0 && ch != '\n') { }
                List<ParcelFileDescriptor> pf = new ArrayList<>(); StringBuilder txt = new StringBuilder(); List<FileDescriptor> fds = new ArrayList<>();
                synchronized (conns) { for (int i = 0; i < conns.size(); i++) { ParcelFileDescriptor d = ParcelFileDescriptor.fromFd(conns.get(i).getFileDescriptor()); pf.add(d); fds.add(d.getFileDescriptor()); txt.append(kinds.get(i)).append(' ').append(names.get(i)).append('\n'); } }
                txt.append("end\n"); s.setFileDescriptorsForSend(fds.toArray(new FileDescriptor[0])); OutputStream out = s.getOutputStream(); out.write(txt.toString().getBytes()); out.flush();
                for (ParcelFileDescriptor d : pf) d.close();
            } catch (IOException e) { if (srv == null) return; }
        }
    }

    void closeUsb() { synchronized (conns) { for (UsbDeviceConnection c : conns) c.close(); conns.clear(); kinds.clear(); names.clear(); } }

    /** Ask the program to quit (a running scan gets saved first), then let go of the USB devices. */
    void stopRootless() {
        try { HttpURLConnection c = (HttpURLConnection) new URL(URL + "cmd?do=quit").openConnection(); c.setRequestMethod("POST"); c.setRequestProperty("X-Scanner", "1"); c.setConnectTimeout(800); c.setReadTimeout(1500); c.getResponseCode(); c.disconnect(); } catch (IOException e) { }
        if (proc != null) { try { if (!proc.waitFor(30, TimeUnit.SECONDS)) proc.destroy(); } catch (InterruptedException e) { proc.destroy(); } proc = null; }
        LocalServerSocket s = srv; srv = null; if (s != null) try { s.close(); } catch (IOException e) { }
        closeUsb();
    }

    void copyAssets(String dir, File to) throws IOException {
        to.mkdirs(); for (String n : getAssets().list(dir)) try (InputStream in = getAssets().open(dir + "/" + n); OutputStream out = new FileOutputStream(new File(to, n))) { byte[] b = new byte[65536]; int k; while ((k = in.read(b)) > 0) out.write(b, 0, k); }
    }

    // ------------------------------------------------------------------ both
    static boolean up() {                                 // asks /ping, not /status: /status wakes the cameras
        try { HttpURLConnection c = (HttpURLConnection) new URL(URL + "ping").openConnection(); c.setConnectTimeout(800); c.setReadTimeout(1500); int r = c.getResponseCode(); c.disconnect(); return r == 200; } catch (IOException e) { return false; }
    }
    static String state() {
        try { HttpURLConnection c = (HttpURLConnection) new URL(URL + "ping").openConnection(); c.setConnectTimeout(800); c.setReadTimeout(1500); InputStream in = c.getInputStream(); byte[] b = new byte[32]; int n = in.read(b); c.disconnect(); return n > 0 ? new String(b, 0, n).trim() : ""; } catch (IOException e) { return ""; }
    }

    void page(String path) {
        menu.setVisibility(View.GONE); if (web != null) { web.loadUrl(URL + path); return; }
        web = new WebView(this); web.setBackgroundColor(0xff111418); web.getSettings().setJavaScriptEnabled(true); web.getSettings().setDomStorageEnabled(true); web.getSettings().setAllowFileAccess(false);
        web.setWebChromeClient(new WebChromeClient());                 // without it the page's confirm() dialogs (Delete) silently answer "no"
        web.addJavascriptInterface(new Bridge(), "ScannerApp");
        web.setWebViewClient(new WebViewClient() { @Override public boolean shouldOverrideUrlLoading(WebView v, WebResourceRequest r) { return !r.getUrl().toString().startsWith(URL); } });      // only ever our own page
        root.addView(web, 0, new FrameLayout.LayoutParams(-1, -1)); web.loadUrl(URL + path);
    }

    @SuppressWarnings("deprecation") @Override public void onBackPressed() {
        if (web == null) { super.onBackPressed(); return; }
        if (web.canGoBack()) { web.goBack(); return; }                           // inside the pages: one step back
        new Thread(() -> { String st = state(); runOnUiThread(() -> {               // only a running scan is worth asking about
            if (isDestroyed() || web == null) return;
            if (st.equals("scanning") || st.equals("finishing")) new AlertDialog.Builder(this).setTitle("A scan is running").setMessage("Stop it and save what you have?")
                .setPositiveButton("Stop + save", (d, w) -> close()).setNegativeButton("Keep scanning", null).show();
            else close(); }); }).start();
    }

    void close() { root.removeView(web); web.destroy(); web = null; menu("Stopping...", false); new Thread(() -> { if (rootless || proc != null) stopRootless(); else su(START + " stop"); runOnUiThread(() -> { if (!isDestroyed()) menu("", true); }); }).start(); }

    /** Called by the page. */
    class Bridge {
        @JavascriptInterface public void exported(String path) {
            String shown = path.startsWith("/data/media/0/") ? path.substring(14) : path;
            File f = new File(path), ext = getExternalFilesDir(null);
            if (ext != null && path.startsWith(ext.getPath())) {            // without root the export is in our private folder: put it in Download for the user
                try { shown = "Download/" + toDownloads(f); f.delete(); } catch (IOException e) { shown = path + " (couldn't copy to Download: " + e.getMessage() + ")"; }
            }
            final String s = shown; runOnUiThread(() -> Toast.makeText(Main.this, "Saved to " + s, Toast.LENGTH_LONG).show());
        }
    }
    String toDownloads(File f) throws IOException {
        ContentValues v = new ContentValues(); v.put(MediaStore.Downloads.DISPLAY_NAME, f.getName()); v.put(MediaStore.Downloads.RELATIVE_PATH, "Download/"); v.put(MediaStore.Downloads.MIME_TYPE, f.getName().endsWith(".zip") ? "application/zip" : "application/octet-stream");
        Uri u = getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v); if (u == null) throw new IOException("MediaStore refused");
        try (InputStream in = new FileInputStream(f); OutputStream out = getContentResolver().openOutputStream(u)) { byte[] b = new byte[1 << 20]; int k; while ((k = in.read(b)) > 0) out.write(b, 0, k); }
        return f.getName();
    }

    // In the background the page stops asking the scanner for news; after 20 s without a look it rests the cameras + Nano (battery).
    @Override protected void onPause() { super.onPause(); if (web != null) { web.onPause(); web.pauseTimers(); } }
    @Override protected void onResume() { super.onResume(); if (web != null) { web.resumeTimers(); web.onResume(); } }
    @Override protected void onDestroy() { if (web != null) web.destroy(); if (proc != null) new Thread(this::stopRootless).start(); super.onDestroy(); }
}
