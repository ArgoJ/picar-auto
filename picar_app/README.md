# PiCar Flutter Mobile App

Mobile Cockpit-App (Android & iOS) zur Live-Kameraansicht (Front- & Armkamera) und Steuerung des ROS 2 PiCar im lokalen WLAN.

## Funktionen
- **Live-Kamera (MJPEG):** Vollbild-Stream der Front- (`/stream/front`) und Armkamera (`/stream/arm`), 1-Tap-Umschalten, optionales Bild-in-Bild und 90°-Drehbutton.
- **Steuerung (WebSocket `/ws`):**
  - Virtueller Fahr-Joystick (Fahren & Lenken über `/cmd_vel_raw` -> `abs_node` -> `/cmd_vel`) + Tempo-Limit (`50 % / 75 % / 100 %`).
  - **ABS-Bremse** Haltebutton (`/picar/brake` inkl. rotem WS2812-Bremslicht).
  - **Roboterarm-Modus:** 2D-Stick (`r` / `φ`), Hoch/Runter (`z`), Greifer Auf/Zu (`/gripper/toggle`) und Arm-Home (`/picar/arm/home`).
  - **Schnell-Buttons:** WS2812-Modus weiterschalten (`off → normal → breathing → police`), Board-LEDs, Hupe und Notstopp (`/picar/motor/stop`).
- **Live-Telemetrie:** Akku (Spannung & %), Ultraschall-Abstand, ABS-Status, WS2812-Status.

## 1. Auf dem Raspberry Pi starten
`picar_app_bridge` wird automatisch mit gestartet (Port `8080`):
```bash
ros2 launch picar_bringup picar.launch.py
```
*(Standard-IP dieses Pi: `192.168.178.94:8080` bzw. `pi-ros.local:8080` – in der App oben links jederzeit anpassbar.)*

## 2. Flutter-App auf PC / Mac bauen und aufs Handy installieren
Auf einem Rechner mit installiertem Flutter SDK den Ordner `picar_app/` öffnen:

```bash
cd picar_app
flutter create . --platforms=android,ios,web
flutter pub get
dart run flutter_launcher_icons
```

### Wichtige Netzwerk-Freigabe fürs lokale WLAN (HTTP/WS ohne HTTPS)
- **Android** (`android/app/src/main/AndroidManifest.xml`):
  1. Vor `<application ...>`:
     ```xml
     <uses-permission android:name="android.permission.INTERNET" />
     ```
  2. Im `<application ...>`-Tag ergänzen:
     ```xml
     android:usesCleartextTraffic="true"
     ```
- **iOS** (`ios/Runner/Info.plist`):
  ```xml
  <key>NSAppTransportSecurity</key>
  <dict>
      <key>NSAllowsLocalNetworking</key>
      <true/>
  </dict>
  ```

### App starten / APK bauen
```bash
# Direkt auf angeschlossenem Handy starten:
flutter run

# Oder Android-APK erzeugen:
flutter build apk --release
```
