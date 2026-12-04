package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/** The SDK driver's check that froze the pose on 4 Dec, and that overwriting its last accepted read frees it. */
public class OdometryDriverCacheTest {
  private static final int HEADING_THRESHOLD_RAD = 120; // The driver's own, in update()

  /** A driver with no I2C device behind it: only its fields and the check are used. */
  private static GoBildaPinpointDriver bareDriver() throws Exception {
    Class<?> unsafeClass = Class.forName("sun.misc.Unsafe"); // Not in android.jar, so by name
    Field unsafeField = unsafeClass.getDeclaredField("theUnsafe");
    unsafeField.setAccessible(true);
    return (GoBildaPinpointDriver) unsafeClass.getMethod("allocateInstance", Class.class)
        .invoke(unsafeField.get(null), GoBildaPinpointDriver.class);
  }

  /** The heading the driver would keep, given the one it holds and the one just read. */
  private static float headingKept(GoBildaPinpointDriver driver, float read) throws Exception {
    Field held = GoBildaPinpointDriver.class.getDeclaredField("hOrientation");
    held.setAccessible(true);
    Method check = GoBildaPinpointDriver.class.getDeclaredMethod(
        "isPositionCorrupt", float.class, float.class, int.class, boolean.class);
    check.setAccessible(true);
    return (Float) check.invoke(driver, held.getFloat(driver), read, HEADING_THRESHOLD_RAD, false);
  }

  private static void hold(GoBildaPinpointDriver driver, float heading) throws Exception {
    Field held = GoBildaPinpointDriver.class.getDeclaredField("hOrientation");
    held.setAccessible(true);
    held.setFloat(driver, heading);
  }

  @Test
  public void the1338ResetWasThrownAwayAndZeroTakesIt() throws Exception {
    GoBildaPinpointDriver driver = bareDriver();
    hold(driver, 130.87f); // 13:35's last heading, 20.8 turns
    assertEquals("the driver keeps the old heading", 130.87f, headingKept(driver, 0.001f), 1e-4);

    assertTrue(OdometrySubsystem.setCachedReads(driver, 0f));
    assertEquals(0.001f, headingKept(driver, 0.001f), 1e-6);
  }

  @Test
  public void nanTakesAnyRead() throws Exception {
    GoBildaPinpointDriver driver = bareDriver();
    hold(driver, 140.89f); // 11:34's last heading
    assertTrue(OdometrySubsystem.setCachedReads(driver, Float.NaN));
    assertEquals(-1.0757f, headingKept(driver, -1.0757f), 1e-6);
  }

  @Test
  public void under19TurnsWasNeverThrownAway() throws Exception {
    GoBildaPinpointDriver driver = bareDriver();
    hold(driver, 119.46f); // 11:45's last heading: the OpMode after it read READY
    assertEquals(0f, headingKept(driver, 0f), 1e-6);
  }
}
