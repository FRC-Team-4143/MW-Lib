package com.marswars.bt.monitor;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.marswars.bt.core.PortInfo;
import com.marswars.bt.core.PortType;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class NetworkParameterStoreTest {
    private final MockTunableBackend backend_ = new MockTunableBackend();

    @BeforeEach
    void installBackend() {
        TunableRegistry.registerBackend("", backend_);
    }

    @AfterEach
    void resetRegistry() {
        TunableRegistry.reset();
    }

    @Test
    void publishesTypedDefaultsUnderTuning() {
        NetworkParameterStore store = new NetworkParameterStore();
        PortInfo wait = PortInfo.input("wait_msec", PortType.INT, "3000", "");
        PortInfo speed = PortInfo.input("speed", PortType.DOUBLE, "1.5", "");
        PortInfo flag = PortInfo.input("enabled", PortType.BOOLEAN, "true", "");
        PortInfo name = PortInfo.input("target", PortType.STRING, "HUB", "");

        assertEquals(3000, store.value("Autos/Test/wait_msec", wait));
        assertEquals(1.5, store.value("Autos/Test/speed", speed));
        assertEquals(true, store.value("Autos/Test/enabled", flag));
        assertEquals("HUB", store.value("Autos/Test/target", name));

        // Published at the same paths as MwLog.tunable
        assertEquals(3000.0, backend_.getDouble("/Tuning/Autos/Test/wait_msec"));
        assertEquals("HUB", backend_.getValue("/Tuning/Autos/Test/target", String.class));

        // Untuned entry follows an edited XML default...
        PortInfo new_wait = PortInfo.input("wait_msec", PortType.INT, "2500", "");
        assertEquals(2500, store.value("Autos/Test/wait_msec", new_wait));

        // ...but a value tuned on the dashboard is kept.
        backend_.setDouble("/Tuning/Autos/Test/speed", 4.0);
        backend_.update();
        PortInfo new_speed = PortInfo.input("speed", PortType.DOUBLE, "2.0", "");
        assertEquals(4.0, store.value("Autos/Test/speed", new_speed));
    }
}
