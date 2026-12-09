package com.nxp.example.smartgreenhouse.services.mqtt;

/**
 * Pengganti BrokerConfig firmware untuk simulator (aslinya membaca alamat dari flash).
 * -Dsim.broker=tcp://host:port       broker cloud (default 127.0.0.1:1883)
 * -Dsim.edge_broker=tcp://host:port  broker edge Jetson (kosong = mode 1 broker)
 */
public final class BrokerConfig {
    private BrokerConfig() {
    }

    public static String loadBrokerUri() {
        return System.getProperty("sim.broker", "tcp://127.0.0.1:1883");
    }

    public static String loadEdgeBrokerUri(String primaryBrokerUri) {
        String edge = System.getProperty("sim.edge_broker", "");
        if (edge == null || edge.isEmpty() || edge.equalsIgnoreCase(primaryBrokerUri)) {
            return null;
        }
        return edge;
    }
}
