package local.scanner3d;

import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.net.LocalServerSocket;
import android.net.LocalSocket;
import android.os.Build;
import android.os.ParcelFileDescriptor;
import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileDescriptor;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.json.JSONArray;
import org.json.JSONObject;

/**
 * The scanning engine (C++, native/scanner.cpp) runs as its own process: as root where the phone has it and the rooted
 * install is there (kernel camera driver, USB sleep: the most efficient), else as this app's child, streaming the cameras
 * itself over the USB devices this app hands it. It's started once when the app opens and kept while the app is open.
 * The app talks to it over one long-lived local connection (port 8766, framed answers): no web server, no browser.
 */
public class Engine {
    static final int PORT = 8766; static final String START = "sh /data/local/scanner/start.sh", SOCK = "scanner3d.usb", PERM = "local.scanner3d.USB_PERMISSION";
    final Activity a; String mode; boolean rootless; Process proc; Socket sock; DataInputStream in; OutputStream out;
    final List<UsbDeviceConnection> conns = new ArrayList<>(); final List<String> kinds = new ArrayList<>(), names = new ArrayList<>(); LocalServerSocket srv;
    CountDownLatch camLatch; volatile String status = "";             // what the menu shows while starting

    Engine(Activity a, String mode) { this.a = a; this.mode = mode; }

    static class Res { int code; String type; byte[] body; String text() { return new String(body); } }

    /** One request ("GET /status", "POST /cmd?do=start"): the answer, or null if the engine isn't there. */
    synchronized Res call(String line) {
        for (int attempt = 0; attempt < 2; attempt++) {
            try {
                if (sock == null) { Socket s = new Socket(); s.connect(new InetSocketAddress("127.0.0.1", PORT), 500); s.setTcpNoDelay(true); s.setSoTimeout(60000); sock = s; in = new DataInputStream(s.getInputStream()); out = s.getOutputStream(); }
                out.write((line + "\n").getBytes()); out.flush();
                Res r = new Res(); r.code = u32(); byte[] t = new byte[u32()]; in.readFully(t); r.type = new String(t); r.body = new byte[u32()]; in.readFully(r.body); return r;
            } catch (IOException e) { close(); }
        }
        return null;
    }
    int u32() throws IOException { byte[] b = new byte[4]; in.readFully(b); return ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN).getInt(); }
    synchronized void close() { try { if (sock != null) sock.close(); } catch (IOException e) { } sock = null; }
    JSONObject json(String path) { Res r = call("GET " + path); try { return r == null || r.code != 200 ? null : new JSONObject(r.text()); } catch (Exception e) { return null; } }
    JSONArray jsonArray(String path) { Res r = call("GET " + path); try { return r == null || r.code != 200 ? null : new JSONArray(r.text()); } catch (Exception e) { return null; } }
    boolean cmd(String what, String v) { try { return call("POST /cmd?do=" + what + "&v=" + java.net.URLEncoder.encode(v, "UTF-8")) != null; } catch (Exception e) { return false; } }
    boolean up() { Res r = call("GET /ping"); return r != null && r.code == 200; }
    String state() { Res r = call("GET /ping"); return r == null ? "" : r.text().trim(); }

    /** Start the engine if it isn't running; "" when it answers, else what went wrong. Runs on a background thread. */
    static final Object LIFE = new Object();                          // start and stop take turns
    String start() { synchronized (LIFE) { return startLocked(); } }
    String startLocked() {
        if (up()) return "";
        boolean useRoot = mode.equals("root") || (mode.equals("auto") && rootInstalled());
        rootless = !useRoot; String err = useRoot ? su(START) : startRootless(); if (!err.isEmpty() && !useRoot) return err;
        for (int i = 0; i < 40; i++) { if (up()) return ""; try { Thread.sleep(150); } catch (InterruptedException e) { break; } }
        return useRoot ? "The scanner didn't start. Did you allow root access? (Magisk > Superuser)" + (err.isEmpty() ? "" : "\n" + err) : "The scanner didn't start. See Android/data/local.scanner3d/files/log.txt";
    }

    /** Ask it to quit (a running scan gets saved first), then let go of everything. */
    void stop() {
        if (rootless || proc != null) {
            cmd("quit", "");
            if (proc != null) { try { if (!proc.waitFor(30, TimeUnit.SECONDS)) proc.destroy(); } catch (InterruptedException e) { proc.destroy(); } proc = null; }
            LocalServerSocket s = srv; srv = null; if (s != null) try { s.close(); } catch (IOException e) { }
            closeUsb();
        } else su(START + " stop");
        close();
    }

    static boolean rootInstalled() { return su("test -x /data/local/scanner/scanner && echo yes").trim().endsWith("yes"); }
    static String su(String c) {
        try {
            Process p = new ProcessBuilder("su", "-c", c).redirectErrorStream(true).start(); p.getOutputStream().close(); InputStream i = p.getInputStream(); ByteArrayOutputStream o = new ByteArrayOutputStream(); byte[] b = new byte[2048]; int n;
            while ((n = i.read(b)) > 0 && o.size() < 4000) o.write(b, 0, n); p.waitFor(20, TimeUnit.SECONDS); return o.toString().trim();
        } catch (IOException | InterruptedException e) { return "No root access: " + e.getMessage(); }
    }

    // ------------------------------------------------------------------ without root
    String startRootless() {
        File ext = a.getExternalFilesDir(null), www = new File(a.getFilesDir(), "www"), calib = new File(ext, "calib.txt");
        try { copyAssets("www", www); } catch (IOException e) { return "Can't unpack the app's files: " + e.getMessage(); }
        if (a.checkSelfPermission(android.Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {     // Android 9+: no USB camera access without it
            status = "Allow camera access (needed to use the USB cameras)"; camLatch = new CountDownLatch(1); a.runOnUiThread(() -> a.requestPermissions(new String[]{android.Manifest.permission.CAMERA}, 1));
            try { camLatch.await(90, TimeUnit.SECONDS); } catch (InterruptedException e) { }
            if (a.checkSelfPermission(android.Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) return "Camera access is needed to use the USB cameras.";
        }
        status = "Looking for the cameras and the Arduino..."; UsbManager um = (UsbManager) a.getSystemService(Context.USB_SERVICE); closeUsb();
        for (UsbDevice d : um.getDeviceList().values()) {
            int v = d.getVendorId(), p = d.getProductId(); String kind = v == 0x0c45 && p == 0x636d ? "cam" : v == 0x1a86 && (p == 0x7523 || p == 0x5523) ? "nano" : null; if (kind == null) continue;
            if (!um.hasPermission(d)) { status = "Allow access to the " + (kind.equals("cam") ? "camera" : "Arduino") + " (tick \"always\" to skip this next time)"; if (!ask(um, d)) continue; }
            UsbDeviceConnection c = um.openDevice(d); if (c == null) continue;
            if (kind.equals("nano")) for (int i = 0; i < d.getInterfaceCount(); i++) c.claimInterface(d.getInterface(i), true);   // cameras: the engine takes them from the kernel driver only while streaming
            synchronized (conns) { conns.add(c); kinds.add(kind); names.add(d.getDeviceName()); }
        }
        try { srv = new LocalServerSocket(SOCK); } catch (IOException e) { return "Can't open the USB handover socket: " + e.getMessage(); }
        Thread t = new Thread(this::serveUsb); t.setDaemon(true); t.start();
        File exe = new File(a.getApplicationInfo().nativeLibraryDir, "libscanner.so"), scans = new File(ext, "Scans"), exports = new File(ext, "exports"); scans.mkdirs(); exports.mkdirs();
        try {
            proc = new ProcessBuilder("/system/bin/sh", "-c", "\"$0\" \"$@\"; echo \"[scanner exited: $?]\"", exe.getPath(), "--calib", calib.getPath(), "--www", www.getPath(), "--scans", scans.getPath(), "--exports", exports.getPath(), "--usb-socket", SOCK)
                .redirectErrorStream(true).redirectOutput(new File(ext, "log.txt")).start();
        } catch (IOException e) { return "Can't start the scanner program: " + e.getMessage(); }
        return "";
    }
    boolean ask(UsbManager um, UsbDevice d) {
        CountDownLatch done = new CountDownLatch(1); boolean[] ok = {false};
        BroadcastReceiver r = new BroadcastReceiver() { @Override public void onReceive(Context c, Intent i) { ok[0] = i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false); done.countDown(); } };
        if (Build.VERSION.SDK_INT >= 33) a.registerReceiver(r, new IntentFilter(PERM), Context.RECEIVER_NOT_EXPORTED); else a.registerReceiver(r, new IntentFilter(PERM));
        um.requestPermission(d, PendingIntent.getBroadcast(a, 0, new Intent(PERM).setPackage(a.getPackageName()), PendingIntent.FLAG_MUTABLE | PendingIntent.FLAG_UPDATE_CURRENT));
        try { done.await(90, TimeUnit.SECONDS); } catch (InterruptedException e) { }
        a.unregisterReceiver(r); return ok[0];
    }
    /** The engine asks "devices"; it gets "cam <name>" / "nano <name>" lines + "end", with the open devices attached (SCM_RIGHTS). */
    void serveUsb() {
        while (srv != null) {
            try (LocalSocket s = srv.accept()) {
                InputStream i = s.getInputStream(); int ch; while ((ch = i.read()) >= 0 && ch != '\n') { }
                List<ParcelFileDescriptor> pf = new ArrayList<>(); StringBuilder txt = new StringBuilder(); List<FileDescriptor> fds = new ArrayList<>();
                synchronized (conns) { for (int k = 0; k < conns.size(); k++) { ParcelFileDescriptor d = ParcelFileDescriptor.fromFd(conns.get(k).getFileDescriptor()); pf.add(d); fds.add(d.getFileDescriptor()); txt.append(kinds.get(k)).append(' ').append(names.get(k)).append('\n'); } }
                txt.append("end\n"); s.setFileDescriptorsForSend(fds.toArray(new FileDescriptor[0])); OutputStream o = s.getOutputStream(); o.write(txt.toString().getBytes()); o.flush();
                for (ParcelFileDescriptor d : pf) d.close();
            } catch (IOException e) { if (srv == null) return; }
        }
    }
    void closeUsb() { synchronized (conns) { for (UsbDeviceConnection c : conns) c.close(); conns.clear(); kinds.clear(); names.clear(); } }
    void copyAssets(String dir, File to) throws IOException {
        to.mkdirs(); for (String n : a.getAssets().list(dir)) try (InputStream i = a.getAssets().open(dir + "/" + n); OutputStream o = new FileOutputStream(new File(to, n))) { byte[] b = new byte[65536]; int k; while ((k = i.read(b)) > 0) o.write(b, 0, k); }
    }
}
