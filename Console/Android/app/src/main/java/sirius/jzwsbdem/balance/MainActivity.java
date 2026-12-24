package sirius.jzwsbdem.balance;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.*;
import android.bluetooth.le.*;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Base64;
import android.webkit.JavascriptInterface;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.UUID;

@SuppressLint("MissingPermission")
public final class MainActivity extends Activity {
    private static final UUID ServiceId = UUID.fromString("0000ffe0-0000-1000-8000-00805f9b34fb");
    private static final UUID DataId = UUID.fromString("0000ffe1-0000-1000-8000-00805f9b34fb");
    private static final UUID NotifyId = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");
    private static final byte[] Neutral = {(byte) 0xaa, 0x55, 0x15, 3, 0, 0, 0, 0x16};

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final ArrayDeque<byte[]> writes = new ArrayDeque<>();
    private final LinkedHashMap<String, BluetoothDevice> devices = new LinkedHashMap<>();
    private WebView web;
    private BluetoothAdapter adapter;
    private BluetoothLeScanner scanner;
    private BluetoothGatt gatt;
    private BluetoothGattCharacteristic data;
    private volatile boolean ready;
    private volatile boolean foreground;
    private boolean writing;
    private String pendingExportText;
    private final Runnable writeTimeout = () -> Disconnect("BLE write timed out");
    private final Runnable scanTimeout = this::FinishScan;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        BluetoothManager manager = getSystemService(BluetoothManager.class);
        adapter = manager == null ? null : manager.getAdapter();
        web = new WebView(this);
        web.getSettings().setJavaScriptEnabled(true);
        web.getSettings().setAllowContentAccess(false);
        web.getSettings().setBlockNetworkLoads(true);
        web.setWebViewClient(new WebViewClient() {
            @Override public boolean shouldOverrideUrlLoading(WebView view, android.webkit.WebResourceRequest request) {
                return true;
            }
        });
        web.addJavascriptInterface(new Bridge(), "NativeBLE");
        setContentView(web);
        web.loadUrl("file:///android_asset/index.html");
    }

    private final class Bridge {
        @JavascriptInterface public void connect() { handler.post(MainActivity.this::RequestScan); }
        @JavascriptInterface public void disconnect() { handler.post(() -> Disconnect("Disconnected")); }
        @JavascriptInterface public boolean write(String encoded) {
            if (!ready || encoded.length() > 28) return false;
            byte[] frame;
            try { frame = Base64.decode(encoded, Base64.DEFAULT); }
            catch (IllegalArgumentException error) { return false; }
            if (frame.length < 5 || frame.length > 20 || (IsMotion(frame) && !foreground)) return false;
            handler.post(() -> QueueWrite(frame));
            return true;
        }
        @JavascriptInterface public void exportText(String fileName, String content) {
            handler.post(() -> StartExport(fileName, content));
        }
        @JavascriptInterface public void importText() {
            handler.post(MainActivity.this::StartImport);
        }
    }

    private void StartExport(String fileName, String content) {
        if (content == null) return;
        pendingExportText = content;
        Intent intent = new Intent(Intent.ACTION_CREATE_DOCUMENT);
        intent.addCategory(Intent.CATEGORY_OPENABLE);
        intent.setType("text/plain");
        intent.putExtra(Intent.EXTRA_TITLE, (fileName == null || fileName.isEmpty()) ? "balance-car-params.txt" : fileName);
        try {
            startActivityForResult(intent, 3);
        } catch (Exception error) {
            pendingExportText = null;
            Script("exportResult(false," + JSONObject.quote("File picker unavailable") + ")");
        }
    }

    private void StartImport() {
        Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT);
        intent.addCategory(Intent.CATEGORY_OPENABLE);
        intent.setType("*/*");
        intent.putExtra(Intent.EXTRA_MIME_TYPES, new String[]{"text/plain", "text/*"});
        try {
            startActivityForResult(intent, 4);
        } catch (Exception error) {
            Script("importResult(false," + JSONObject.quote("File picker unavailable") + ")");
        }
    }

    private boolean IsMotion(byte[] frame) {
        return frame[2] == 0x15 && (frame.length != Neutral.length || frame[4] != 0 || frame[5] != 0 || frame[6] != 0);
    }

    private void QueueWrite(byte[] frame) {
        if (!ready || (IsMotion(frame) && !foreground)) return;
        if (frame[2] == 0x15) writes.removeIf(pending -> pending[2] == 0x15);
        if (writes.size() >= 12) {
            if (IsMotion(frame)) return;
            Disconnect("BLE send queue full");
            return;
        }
        writes.addLast(frame);
        WriteNext();
    }

    private void WriteNext() {
        if (!ready || writing || writes.isEmpty()) return;
        byte[] frame = writes.removeFirst();
        writing = true;
        boolean sent;
        if (Build.VERSION.SDK_INT >= 33) {
            sent = gatt.writeCharacteristic(data, frame, BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE) == BluetoothStatusCodes.SUCCESS;
        } else {
            data.setWriteType(BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE);
            data.setValue(frame);
            sent = gatt.writeCharacteristic(data);
        }
        if (!sent) {
            Disconnect("BLE write failed");
            return;
        }
        handler.postDelayed(writeTimeout, 1500);
    }

    private String[] Permissions() {
        return Build.VERSION.SDK_INT >= 31
            ? new String[]{Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT}
            : new String[]{Manifest.permission.ACCESS_FINE_LOCATION};
    }

    private void RequestScan() {
        if (adapter == null) { State(false, "BLE unavailable"); return; }
        for (String permission : Permissions()) {
            if (checkSelfPermission(permission) != PackageManager.PERMISSION_GRANTED) {
                requestPermissions(Permissions(), 1);
                return;
            }
        }
        if (!adapter.isEnabled()) {
            startActivityForResult(new Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE), 2);
            return;
        }
        if (scanner != null || gatt != null) return;
        scanner = adapter.getBluetoothLeScanner();
        if (scanner == null) { State(false, "Scanner unavailable"); return; }
        devices.clear();
        State(false, "Scanning…");
        scanner.startScan(null, new ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build(), scan);
        handler.postDelayed(scanTimeout, 5000);
    }

    @Override public void onRequestPermissionsResult(int request, String[] permissions, int[] results) {
        super.onRequestPermissionsResult(request, permissions, results);
        if (request != 1) return;
        if (results.length == 0) { State(false, "Permission required"); return; }
        for (int result : results) if (result != PackageManager.PERMISSION_GRANTED) { State(false, "Permission required"); return; }
        RequestScan();
    }

    @Override protected void onActivityResult(int request, int result, Intent intent) {
        super.onActivityResult(request, result, intent);
        if (request == 2 && result == RESULT_OK) {
            RequestScan();
            return;
        }
        if (request == 3) {
            String content = pendingExportText;
            pendingExportText = null;
            Uri uri = (result == RESULT_OK && intent != null) ? intent.getData() : null;
            if (uri == null || content == null) {
                Script("exportResult(false," + JSONObject.quote("Export cancelled") + ")");
                return;
            }
            try (OutputStream out = getContentResolver().openOutputStream(uri, "wt")) {
                if (out == null) throw new IllegalStateException("Cannot open output stream");
                out.write(content.getBytes(StandardCharsets.UTF_8));
                out.flush();
                Script("exportResult(true," + JSONObject.quote("Exported parameters to TXT") + ")");
            } catch (Exception error) {
                Script("exportResult(false," + JSONObject.quote("Export failed · " + error.getMessage()) + ")");
            }
            return;
        }
        if (request == 4) {
            Uri uri = (result == RESULT_OK && intent != null) ? intent.getData() : null;
            if (uri == null) {
                Script("importResult(false," + JSONObject.quote("Import cancelled") + ")");
                return;
            }
            try (InputStream in = getContentResolver().openInputStream(uri)) {
                if (in == null) throw new IllegalStateException("Cannot open input stream");
                ByteArrayOutputStream buf = new ByteArrayOutputStream();
                byte[] chunk = new byte[4096];
                int n;
                while ((n = in.read(chunk)) != -1) {
                    if (buf.size() + n > 262144) throw new IllegalStateException("File too large");
                    buf.write(chunk, 0, n);
                }
                String text = new String(buf.toByteArray(), StandardCharsets.UTF_8);
                Script("importText(" + JSONObject.quote(text) + ")");
            } catch (Exception error) {
                Script("importResult(false," + JSONObject.quote("Import read failed · " + error.getMessage()) + ")");
            }
        }
    }

    private final ScanCallback scan = new ScanCallback() {
        @Override public void onScanResult(int type, ScanResult result) {
            handler.post(() -> {
                BluetoothDevice device = result.getDevice();
                if (scanner != null) devices.put(device.getAddress(), device);
            });
        }
        @Override public void onScanFailed(int error) { handler.post(() -> Disconnect("Scan failed · " + error)); }
    };

    private void StopScan() {
        handler.removeCallbacks(scanTimeout);
        if (scanner != null) scanner.stopScan(scan);
        scanner = null;
    }

    private void FinishScan() {
        StopScan();
        ArrayList<BluetoothDevice> found = new ArrayList<>(devices.values());
        found.sort((left, right) -> Boolean.compare(IsHC08(right), IsHC08(left)));
        if (found.isEmpty()) { State(false, "No BLE devices found"); return; }
        String[] names = new String[found.size()];
        for (int i = 0; i < names.length; i++) {
            BluetoothDevice device = found.get(i);
            names[i] = (device.getName() == null ? "BLE device" : device.getName()) + " · " + device.getAddress();
        }
        new AlertDialog.Builder(this).setTitle("Select HC-08")
            .setItems(names, (dialog, index) -> {
                State(false, "Connecting…");
                gatt = found.get(index).connectGatt(this, false, callbacks, BluetoothDevice.TRANSPORT_LE);
                BluetoothGatt pending = gatt;
                handler.postDelayed(() -> { if (gatt == pending && !ready) Disconnect("Connection timed out"); }, 10000);
            }).setNegativeButton("Cancel", (dialog, button) -> State(false, "Disconnected"))
            .setOnCancelListener(dialog -> State(false, "Disconnected")).show();
    }

    private boolean IsHC08(BluetoothDevice device) {
        String name = device.getName();
        return name != null && name.replace("-", "").toUpperCase(java.util.Locale.ROOT).contains("HC08");
    }

    private final BluetoothGattCallback callbacks = new BluetoothGattCallback() {
        @Override public void onConnectionStateChange(BluetoothGatt link, int status, int state) {
            handler.post(() -> {
                if (link != gatt) return;
                if (status != BluetoothGatt.GATT_SUCCESS || state == BluetoothProfile.STATE_DISCONNECTED) {
                    Disconnect("Disconnected");
                } else if (state == BluetoothProfile.STATE_CONNECTED && !link.discoverServices()) {
                    Disconnect("BLE service discovery failed");
                }
            });
        }
        @Override public void onServicesDiscovered(BluetoothGatt link, int status) {
            handler.post(() -> {
                if (link != gatt) return;
                BluetoothGattService service = link.getService(ServiceId);
                data = service == null ? null : service.getCharacteristic(DataId);
                if (status != BluetoothGatt.GATT_SUCCESS || data == null ||
                    (data.getProperties() & BluetoothGattCharacteristic.PROPERTY_WRITE_NO_RESPONSE) == 0 ||
                    !link.setCharacteristicNotification(data, true)) {
                    Disconnect("HC-08 FFE0 / FFE1 unavailable");
                    return;
                }
                BluetoothGattDescriptor descriptor = data.getDescriptor(NotifyId);
                if (descriptor == null) { Disconnect("BLE notifications unavailable"); return; }
                boolean sent;
                if (Build.VERSION.SDK_INT >= 33) {
                    sent = link.writeDescriptor(descriptor, BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE) == BluetoothStatusCodes.SUCCESS;
                } else {
                    descriptor.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE);
                    sent = link.writeDescriptor(descriptor);
                }
                if (!sent) Disconnect("BLE notification setup failed");
            });
        }
        @Override public void onDescriptorWrite(BluetoothGatt link, BluetoothGattDescriptor descriptor, int status) {
            handler.post(() -> {
                if (link != gatt) return;
                if (status != BluetoothGatt.GATT_SUCCESS) { Disconnect("BLE notification setup failed"); return; }
                ready = true;
                State(true, "BLE connected");
            });
        }
        @Override public void onCharacteristicWrite(BluetoothGatt link, BluetoothGattCharacteristic characteristic, int status) {
            handler.post(() -> {
                if (link != gatt) return;
                handler.removeCallbacks(writeTimeout);
                writing = false;
                if (status == BluetoothGatt.GATT_SUCCESS) WriteNext();
                else Disconnect("BLE write failed · " + status);
            });
        }
        @Override public void onCharacteristicChanged(BluetoothGatt link, BluetoothGattCharacteristic characteristic, byte[] value) {
            Receive(link, value);
        }
        @Override public void onCharacteristicChanged(BluetoothGatt link, BluetoothGattCharacteristic characteristic) {
            byte[] value = characteristic.getValue();
            if (value != null) Receive(link, value.clone());
        }
    };

    private void Receive(BluetoothGatt link, byte[] value) {
        String encoded = Base64.encodeToString(value, Base64.NO_WRAP);
        handler.post(() -> { if (ready && link == gatt) Script("receive(" + JSONObject.quote(encoded) + ")"); });
    }

    private void State(boolean connected, String message) {
        Script("state(" + connected + "," + JSONObject.quote(message) + ")");
    }

    private void Script(String call) {
        if (web != null) web.evaluateJavascript("window.MobileBLE && window.MobileBLE." + call, null);
    }

    private void Disconnect(String message) {
        StopScan();
        ready = false;
        if (gatt != null) gatt.close();
        gatt = null;
        data = null;
        writing = false;
        writes.clear();
        handler.removeCallbacks(writeTimeout);
        State(false, message);
    }

    @Override protected void onResume() { super.onResume(); foreground = true; }

    @Override protected void onPause() {
        foreground = false;
        if (ready) QueueWrite(Neutral);
        Script("pause()");
        super.onPause();
    }

    @Override public void onBackPressed() {
        web.evaluateJavascript("window.MobileBLE && window.MobileBLE.back()", result -> {
            if (!"true".equals(result)) moveTaskToBack(true);
        });
    }

    @Override protected void onDestroy() {
        Disconnect("Disconnected");
        if (web != null) web.destroy();
        web = null;
        handler.removeCallbacksAndMessages(null);
        super.onDestroy();
    }
}
