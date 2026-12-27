package com.minidrone.mini_drone

import android.content.Context
import android.net.ConnectivityManager
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import android.os.Handler
import android.os.Looper
import io.flutter.embedding.android.FlutterActivity
import io.flutter.embedding.engine.FlutterEngine
import io.flutter.plugin.common.MethodChannel

/**
 * Le Wi-Fi du drone n'a pas d'accès à Internet : Android enverrait sinon les messages
 * par les données mobiles. On attache donc l'application au réseau Wi-Fi.
 */
class MainActivity : FlutterActivity() {
    private val principal = Handler(Looper.getMainLooper())
    private val connexions by lazy {
        getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
    }
    private var suivi: ConnectivityManager.NetworkCallback? = null

    override fun configureFlutterEngine(flutterEngine: FlutterEngine) {
        super.configureFlutterEngine(flutterEngine)
        MethodChannel(flutterEngine.dartExecutor.binaryMessenger, "mini_drone/reseau")
            .setMethodCallHandler { appel, resultat ->
                if (appel.method == "utiliserWifi") utiliserWifi(resultat) else resultat.notImplemented()
            }
    }

    private fun utiliserWifi(resultat: MethodChannel.Result) {
        liberer()
        var repondu = false
        fun repondre(ok: Boolean) {
            if (!repondu) {
                repondu = true
                resultat.success(ok)
            }
        }
        val rappel = object : ConnectivityManager.NetworkCallback() {
            override fun onAvailable(network: Network) {
                principal.post {
                    if (suivi === this) repondre(connexions.bindProcessToNetwork(network))
                }
            }

            override fun onLost(network: Network) {
                principal.post {
                    if (suivi === this) connexions.bindProcessToNetwork(null)
                }
            }
        }
        suivi = rappel
        val demande = NetworkRequest.Builder()
            .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
            .build()
        connexions.requestNetwork(demande, rappel)
        principal.postDelayed({ repondre(false) }, 2000)
    }

    private fun liberer() {
        suivi?.let { connexions.unregisterNetworkCallback(it) }
        suivi = null
        connexions.bindProcessToNetwork(null)
    }

    override fun onDestroy() {
        liberer()
        super.onDestroy()
    }
}
