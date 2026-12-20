package com.heu.car.web;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.BluetoothDevice;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.webkit.JavascriptInterface;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.view.Window;
import android.view.WindowManager;
import java.util.List;

public class MainActivity extends Activity {
    private WebView webView;
    private BtLink bt;
    private final int BT_PERMISSION = 1001;

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        requestWindowFeature(Window.FEATURE_NO_TITLE);
        getWindow().setFlags(WindowManager.LayoutParams.FLAG_FULLSCREEN, WindowManager.LayoutParams.FLAG_FULLSCREEN);
        bt = new BtLink();
        bt.setListener(new BtLink.Listener() {
            @Override public void onLine(final String line) {
                runOnUiThread(() -> callJs("window.onNativeBtLine(" + quote(line) + ");"));
            }
            @Override public void onLost(final String why) {
                runOnUiThread(() -> callJs("window.onNativeBtLost(" + quote(why) + ");"));
            }
        });
        webView = new WebView(this);
        WebSettings settings = webView.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setDomStorageEnabled(true);
        settings.setAllowFileAccess(true);
        settings.setSaveFormData(false);
        settings.setBuiltInZoomControls(false);
        settings.setDisplayZoomControls(false);
        webView.setWebViewClient(new WebViewClient());
        webView.addJavascriptInterface(new NativeBridge(), "AndroidBt");
        webView.loadUrl("file:///android_asset/track.html");
        setContentView(webView);
        if (android.os.Build.VERSION.SDK_INT >= 31 && checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT}, BT_PERMISSION);
        }
    }

    private void callJs(String js) { if (webView != null) webView.evaluateJavascript(js, null); }
    private static String quote(String s) {
        if (s == null) return "\"\"";
        return "\"" + s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\r", "\\r").replace("\n", "\\n") + "\"";
    }

    private void chooseDevice() {
        if (!bt.available()) { callJs("window.onNativeBtFailed('本机不支持蓝牙');"); return; }
        List<BluetoothDevice> devices = bt.paired();
        if (devices.isEmpty()) { callJs("window.onNativeBtFailed('没有已配对设备，请先在系统蓝牙中配对 HC-05');"); return; }
        String[] names = new String[devices.size()];
        for (int i = 0; i < devices.size(); i++) names[i] = BtLink.nameOf(devices.get(i));
        new AlertDialog.Builder(this).setTitle("选择车端蓝牙").setItems(names, (d, which) -> {
            final BluetoothDevice dev = devices.get(which);
            callJs("window.onNativeBtConnecting();");
            new Thread(() -> {
                String err = bt.connect(dev);
                runOnUiThread(() -> {
                    if (err == null) callJs("window.onNativeBtConnected(" + quote(bt.deviceLabel()) + ");");
                    else callJs("window.onNativeBtFailed(" + quote(err) + ");");
                });
            }, "bt-connect").start();
        }).show();
    }

    public class NativeBridge {
        @JavascriptInterface public void connect() {
            runOnUiThread(() -> {
                if (android.os.Build.VERSION.SDK_INT >= 31 && checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
                    requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT}, BT_PERMISSION);
                    callJs("window.onNativeBtFailed('请允许附近设备权限后再连接');");
                } else chooseDevice();
            });
        }
        @JavascriptInterface public boolean send(String cmd) { return bt.send(cmd); }
        @JavascriptInterface public void disconnect() { bt.close(); }
    }

    @Override public void onDestroy() { if (bt != null) bt.close(); super.onDestroy(); }
    @Override public void onBackPressed() { if (webView != null && webView.canGoBack()) webView.goBack(); else super.onBackPressed(); }
}
