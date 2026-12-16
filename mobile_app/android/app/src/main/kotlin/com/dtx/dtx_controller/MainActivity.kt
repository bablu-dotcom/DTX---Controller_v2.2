package com.dtx.dtx_controller

import android.content.Context
import android.content.Intent
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.net.wifi.WifiManager
import android.net.wifi.WifiNetworkSpecifier
import android.os.Build
import android.os.Bundle
import android.os.PowerManager
import android.provider.Settings
import io.flutter.embedding.android.FlutterActivity
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.MethodChannel

class MainActivity : FlutterActivity() {
    private val channelName = "dtx/network"
    private lateinit var connectivityManager: ConnectivityManager
    private var passiveWifiCallback: ConnectivityManager.NetworkCallback? = null
    private var requestedEspCallback: ConnectivityManager.NetworkCallback? = null
    private var boundNetwork: Network? = null
    private var wifiLock: WifiManager.WifiLock? = null
    private var wakeLock: PowerManager.WakeLock? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        connectivityManager =
            getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        initLocks()
        registerPassiveWifiBinder()
    }

    override fun onResume() {
        super.onResume()
        acquireLocks()
    }

    override fun onPause() {
        releaseLocks()
        super.onPause()
    }

    override fun configureFlutterEngine(flutterEngine: FlutterEngine) {
        super.configureFlutterEngine(flutterEngine)
        MethodChannel(flutterEngine.dartExecutor.binaryMessenger, channelName)
            .setMethodCallHandler { call, result ->
                when (call.method) {
                    "bindCurrentWifi" -> {
                        val bound = bindAnyActiveWifi()
                        result.success(bound)
                    }
                    "connectEspHotspot" -> {
                        connectToEspHotspot(result)
                    }
                    "openWifiSettings" -> {
                        startActivity(Intent(Settings.ACTION_WIFI_SETTINGS))
                        result.success(true)
                    }
                    else -> result.notImplemented()
                }
            }
    }

    override fun onDestroy() {
        releaseLocks()
        passiveWifiCallback?.let {
            try { connectivityManager.unregisterNetworkCallback(it) } catch (_: Exception) {}
        }
        requestedEspCallback?.let {
            try { connectivityManager.unregisterNetworkCallback(it) } catch (_: Exception) {}
        }
        boundNetwork = null
        try { connectivityManager.bindProcessToNetwork(null) } catch (_: Exception) {}
        super.onDestroy()
    }

    private fun initLocks() {
        try {
            val wm = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
            val mode = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                WifiManager.WIFI_MODE_FULL_LOW_LATENCY
            } else {
                @Suppress("DEPRECATION")
                WifiManager.WIFI_MODE_FULL_HIGH_PERF
            }
            wifiLock = wm.createWifiLock(mode, "dtx:wifi_low_latency").apply {
                setReferenceCounted(false)
            }
        } catch (_: Exception) {}
        try {
            val pm = getSystemService(Context.POWER_SERVICE) as PowerManager
            wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "dtx:cpu_link").apply {
                setReferenceCounted(false)
            }
        } catch (_: Exception) {}
    }

    private fun acquireLocks() {
        try { if (wifiLock?.isHeld == false) wifiLock?.acquire() } catch (_: Exception) {}
        try { if (wakeLock?.isHeld == false) wakeLock?.acquire(60 * 60 * 1000L) } catch (_: Exception) {}
    }

    private fun releaseLocks() {
        try { if (wifiLock?.isHeld == true) wifiLock?.release() } catch (_: Exception) {}
        try { if (wakeLock?.isHeld == true) wakeLock?.release() } catch (_: Exception) {}
    }

    private fun registerPassiveWifiBinder() {
        val req = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()

        val cb = object : ConnectivityManager.NetworkCallback() {
            override fun onAvailable(network: Network) {
                boundNetwork = network
                connectivityManager.bindProcessToNetwork(network)
            }

            override fun onLost(network: Network) {
                if (boundNetwork == network) {
                    boundNetwork = null
                    connectivityManager.bindProcessToNetwork(null)
                    bindAnyActiveWifi()
                }
            }
        }
        passiveWifiCallback = cb
        try {
            connectivityManager.registerNetworkCallback(req, cb)
            bindAnyActiveWifi()
        } catch (_: Exception) {
        }
    }

    private fun bindAnyActiveWifi(): Boolean {
        @Suppress("DEPRECATION")
        for (net in connectivityManager.allNetworks) {
            val caps = connectivityManager.getNetworkCapabilities(net) ?: continue
            if (caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                boundNetwork = net
                connectivityManager.bindProcessToNetwork(net)
                return true
            }
        }
        return false
    }

    private fun connectToEspHotspot(result: MethodChannel.Result) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            startActivity(Intent(Settings.ACTION_WIFI_SETTINGS))
            result.success("settings")
            return
        }

        requestedEspCallback?.let {
            try { connectivityManager.unregisterNetworkCallback(it) } catch (_: Exception) {}
            requestedEspCallback = null
        }

        val specifier = WifiNetworkSpecifier.Builder()
            .setSsid("DTX_CONTROLLER_LINK")
            .setWpa2Passphrase("dtx12345")
            .build()

        val request = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .setNetworkSpecifier(specifier)
            .build()

        var replied = false
        val cb = object : ConnectivityManager.NetworkCallback() {
            override fun onAvailable(network: Network) {
                boundNetwork = network
                connectivityManager.bindProcessToNetwork(network)
                if (!replied) {
                    replied = true
                    runOnUiThread { result.success("connected") }
                }
            }

            override fun onUnavailable() {
                if (!replied) {
                    replied = true
                    runOnUiThread { result.success("unavailable") }
                }
            }

            override fun onLost(network: Network) {
                if (boundNetwork == network) {
                    boundNetwork = null
                    connectivityManager.bindProcessToNetwork(null)
                    bindAnyActiveWifi()
                }
            }
        }
        requestedEspCallback = cb
        try {
            connectivityManager.requestNetwork(request, cb)
        } catch (e: Exception) {
            if (!replied) {
                replied = true
                result.success("error:${e.message}")
            }
        }
    }
}
