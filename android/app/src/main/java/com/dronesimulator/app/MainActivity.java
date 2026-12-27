package com.dronesimulator.app;

import android.app.Activity;
import android.graphics.Color;
import android.net.Uri;
import android.os.Bundle;
import android.view.View;
import android.webkit.ServiceWorkerClient;
import android.webkit.ServiceWorkerController;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.Collections;

public final class MainActivity extends Activity {
    private static final String APP_HOST = "appassets.androidplatform.net";
    private static final String APP_URL = "https://" + APP_HOST + "/";

    private WebView webView;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        getWindow().setStatusBarColor(Color.rgb(11, 17, 23));
        getWindow().setNavigationBarColor(Color.rgb(11, 17, 23));
        getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE);

        webView = new WebView(this);
        webView.setBackgroundColor(Color.rgb(11, 17, 23));
        webView.setLayerType(View.LAYER_TYPE_HARDWARE, null);

        WebSettings settings = webView.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setDomStorageEnabled(true);
        settings.setDatabaseEnabled(true);
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(false);
        settings.setSupportZoom(false);
        settings.setCacheMode(WebSettings.LOAD_NO_CACHE);

        AppAssets appAssets = new AppAssets();
        webView.setWebViewClient(new WebViewClient() {
            @Override
            public WebResourceResponse shouldInterceptRequest(
                    WebView view, WebResourceRequest request) {
                return appAssets.response(request.getUrl());
            }

            @Override
            public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                return !isAppUrl(request.getUrl());
            }
        });

        ServiceWorkerController.getInstance().setServiceWorkerClient(new ServiceWorkerClient() {
            @Override
            public WebResourceResponse shouldInterceptRequest(WebResourceRequest request) {
                return appAssets.response(request.getUrl());
            }
        });

        setContentView(webView);
        webView.loadUrl(APP_URL);
    }

    @Override
    public void onBackPressed() {
        if (webView != null && webView.canGoBack()) {
            webView.goBack();
        } else {
            super.onBackPressed();
        }
    }

    private static boolean isAppUrl(Uri uri) {
        return "https".equals(uri.getScheme()) && APP_HOST.equals(uri.getHost());
    }

    private final class AppAssets {
        WebResourceResponse response(Uri uri) {
            if (!isAppUrl(uri)) {
                return notFound();
            }

            String path = uri.getPath();
            if (path == null || path.equals("/")) {
                path = "/index.html";
            }
            String relativePath = path.substring(1);
            if (relativePath.isEmpty() || relativePath.contains("..")
                    || relativePath.contains("\\") || relativePath.startsWith("/")) {
                return notFound();
            }

            try {
                InputStream stream = getAssets().open(relativePath);
                String mimeType = mimeType(relativePath);
                return new WebResourceResponse(
                        mimeType, null, 200, "OK",
                        Collections.singletonMap("Cache-Control", "no-store"), stream);
            } catch (IOException exception) {
                return notFound();
            }
        }

        private String mimeType(String path) {
            if (path.endsWith(".wasm")) return "application/wasm";
            if (path.endsWith(".gltf")) return "model/gltf+json";
            if (path.endsWith(".glb")) return "model/gltf-binary";
            if (path.endsWith(".webmanifest")) return "application/manifest+json";
            if (path.endsWith(".js")) return "text/javascript";
            if (path.endsWith(".css")) return "text/css";
            if (path.endsWith(".svg")) return "image/svg+xml";
            if (path.endsWith(".html")) return "text/html";
            return "application/octet-stream";
        }

        private WebResourceResponse notFound() {
            return new WebResourceResponse(
                    "text/plain", "UTF-8", 404, "Not Found",
                    Collections.emptyMap(),
                    new ByteArrayInputStream(new byte[0]));
        }
    }
}
