package local.scanner3d;

import android.app.Activity;
import android.app.AlertDialog;
import android.graphics.Color;
import android.os.Bundle;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.webkit.JavascriptInterface;
import android.webkit.WebChromeClient;
import android.webkit.WebResourceRequest;
import android.widget.Toast;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.concurrent.TimeUnit;

/** Starts / stops the scanner program (native/scanner, runs as root) and shows its page. */
public class Main extends Activity {
    static final String URL = "http://127.0.0.1:8765/", START = "sh /data/local/scanner/start.sh";
    FrameLayout root; LinearLayout menu; TextView note; Button live, past; WebView web;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        root = new FrameLayout(this); root.setBackgroundColor(0xff111418); root.setFitsSystemWindows(true);
        menu = new LinearLayout(this); menu.setOrientation(LinearLayout.VERTICAL); menu.setGravity(Gravity.CENTER); int p = dp(32); menu.setPadding(p, p, p, p);
        TextView t = new TextView(this); t.setText("3D Scanner"); t.setTextSize(28); t.setTextColor(Color.WHITE); t.setGravity(Gravity.CENTER); menu.addView(t);
        note = new TextView(this); note.setTextSize(15); note.setTextColor(0xffb4bcc4); note.setGravity(Gravity.CENTER); note.setPadding(0, dp(12), 0, dp(20)); menu.addView(note);
        live = button("Scan", "", ""); past = button("Past scans", "", "library.html");
        root.addView(menu, new FrameLayout.LayoutParams(-1, -1)); setContentView(root);
        menu("Checking...", false);
        new Thread(() -> { boolean up = up(); runOnUiThread(() -> { if (up) page(""); else menu("", true); }); }).start();     // still running from before: straight back to it
    }

    int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }

    Button button(String label, String arg, String path) {
        Button x = new Button(this); x.setText(label); x.setAllCaps(false); x.setTextSize(18); LinearLayout.LayoutParams l = new LinearLayout.LayoutParams(dp(260), dp(60)); l.topMargin = dp(10); menu.addView(x, l);
        x.setOnClickListener(v -> start(arg, path)); return x;
    }

    void menu(String text, boolean on) { menu.setVisibility(View.VISIBLE); note.setText(text); live.setEnabled(on); past.setEnabled(on); }

    void start(String arg, String path) {
        menu("Starting...", false);
        new Thread(() -> {
            String out = !arg.isEmpty() || !up() ? su(START + arg) : ""; boolean ok = false; for (int i = 0; i < 40 && !(ok = up()); i++) try { Thread.sleep(250); } catch (InterruptedException e) { break; }
            final boolean up = ok; runOnUiThread(() -> { if (isDestroyed()) return; if (up) page(path); else menu("Could not start.\n" + (out.isEmpty() ? "Did you allow root access? Check Magisk > Superuser." : out), true); });
        }).start();
    }

    /** Runs one command as root; its output, or the error. */
    static String su(String cmd) {
        try {
            Process p = new ProcessBuilder("su", "-c", cmd).redirectErrorStream(true).start(); p.getOutputStream().close(); InputStream in = p.getInputStream(); ByteArrayOutputStream o = new ByteArrayOutputStream(); byte[] b = new byte[2048]; int n;
            while ((n = in.read(b)) > 0 && o.size() < 4000) o.write(b, 0, n); p.waitFor(20, TimeUnit.SECONDS); return o.toString().trim();
        } catch (IOException | InterruptedException e) { return "No root access: " + e.getMessage(); }
    }

    static boolean up() {                                 // asks /ping, not /status: /status wakes the cameras
        try { HttpURLConnection c = (HttpURLConnection) new URL(URL + "ping").openConnection(); c.setConnectTimeout(800); c.setReadTimeout(1500); int r = c.getResponseCode(); c.disconnect(); return r == 200; } catch (IOException e) { return false; }
    }

    void page(String path) {
        menu.setVisibility(View.GONE); if (web != null) { web.loadUrl(URL + path); return; }
        web = new WebView(this); web.setBackgroundColor(0xff111418); web.getSettings().setJavaScriptEnabled(true); web.getSettings().setAllowFileAccess(false);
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

    // In the background the page stops asking the scanner for news; after 20 s without a look it rests the cameras + Nano (battery)
    @Override protected void onPause() { super.onPause(); if (web != null) { web.onPause(); web.pauseTimers(); } }
    @Override protected void onResume() { super.onResume(); if (web != null) { web.resumeTimers(); web.onResume(); } }

    void close() { root.removeView(web); web.destroy(); web = null; menu("Stopping...", false); new Thread(() -> { su(START + " stop"); runOnUiThread(() -> { if (!isDestroyed()) menu("", true); }); }).start(); }
    static String state() {
        try { HttpURLConnection c = (HttpURLConnection) new URL(URL + "ping").openConnection(); c.setConnectTimeout(800); c.setReadTimeout(1500); InputStream in = c.getInputStream(); byte[] b = new byte[32]; int n = in.read(b); c.disconnect(); return n > 0 ? new String(b, 0, n).trim() : ""; } catch (IOException e) { return ""; }
    }

    /** Called by the page. */
    class Bridge {
        @JavascriptInterface public void exported(String path) { runOnUiThread(() -> Toast.makeText(Main.this, "Saved to " + (path.startsWith("/data/media/0/") ? path.substring(14) : path), Toast.LENGTH_LONG).show()); }
    }

    @Override protected void onDestroy() { if (web != null) web.destroy(); super.onDestroy(); }
}
