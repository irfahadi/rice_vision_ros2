#!/usr/bin/env bash
# Build simulator Sink Node dari kode Java ASLI repo npa-vee-rw612.
#
#   sim/rw612_sink/build.sh /path/ke/npa-vee-rw612
#
# Yang dipakai apa adanya dari firmware:
#   services/mqtt/MqttSubscribeService.java, services/mqtt/JsonLite.java,
#   models/actuator/*, models/sensor/SensorData.java
#   services/lora/LoRaNative.java, services/diagnostics/SystemDiagNative.java
# BrokerConfig (aslinya membaca flash) diganti stub: -Dsim.broker=... untuk
# broker cloud, -Dsim.edge_broker=... untuk broker edge (mode 2 broker).
# API MicroEJ (ej.bon.Util, ej.microui.MicroUI, micropaho MqttCallback) dan
# controller UI diganti stub di folder stub/.
set -euo pipefail
RW612_REPO="${1:?pakai: build.sh /path/ke/npa-vee-rw612}"
HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD="$HERE/build"
SRC_ROOT="$RW612_REPO/apps/SmartGreenhouse/src/main/java"
PKG=com/nxp/example/smartgreenhouse
PAHO_VER=1.2.5
PAHO_URL="https://repo1.maven.org/maven2/org/eclipse/paho/org.eclipse.paho.client.mqttv3/$PAHO_VER/org.eclipse.paho.client.mqttv3-$PAHO_VER.jar"

rm -rf "$BUILD/src" "$BUILD/classes"
mkdir -p "$BUILD/src/$PKG/services/mqtt" "$BUILD/src/$PKG/models" "$BUILD/classes" "$BUILD/lib"

cp "$SRC_ROOT/$PKG/services/mqtt/JsonLite.java" "$SRC_ROOT/$PKG/services/mqtt/MqttSubscribeService.java" \
   "$BUILD/src/$PKG/services/mqtt/"
mkdir -p "$BUILD/src/$PKG/services/lora" "$BUILD/src/$PKG/services/diagnostics"
# Metode native diganti badan Java (false / 0 / -1) agar tidak UnsatisfiedLinkError di JVM.
for f in lora/LoRaNative.java diagnostics/SystemDiagNative.java; do
    perl -0pe 's/private static native boolean (\w+)\(([^)]*)\);/private static boolean $1($2) { return false; }/g;
               s/private static native int (getDroppedCount\w*)\(([^)]*)\);/private static int $1($2) { return 0; }/g;
               s/private static native int (\w+)\(([^)]*)\);/private static int $1($2) { return -1; }/g' \
        "$SRC_ROOT/$PKG/services/$f" > "$BUILD/src/$PKG/services/$f"
done
cp -r "$SRC_ROOT/$PKG/models/actuator" "$SRC_ROOT/$PKG/models/sensor" "$BUILD/src/$PKG/models/"

if [ ! -f "$BUILD/lib/paho-unsigned.jar" ]; then
    curl -sSfL -o "$BUILD/lib/paho.jar" "$PAHO_URL"
    cp "$BUILD/lib/paho.jar" "$BUILD/lib/paho-unsigned.jar"
    # Jar resmi di-sign; signature dibuang agar interface MqttCallback bisa diganti
    # versi micropaho (2 method) dari stub/.
    zip -q -d "$BUILD/lib/paho-unsigned.jar" 'META-INF/*.SF' 'META-INF/*.RSA'
fi

javac -nowarn -d "$BUILD/classes" -cp "$BUILD/lib/paho-unsigned.jar" \
      -sourcepath "$BUILD/src:$HERE/stub" \
      "$HERE/stub/SinkNodeSim.java" "$HERE/stub/org/eclipse/paho/client/mqttv3/MqttCallback.java"
echo "OK: jalankan dengan"
echo "  java -Dsim.broker=tcp://127.0.0.1:1883 -cp $BUILD/classes:$BUILD/lib/paho-unsigned.jar SinkNodeSim"
