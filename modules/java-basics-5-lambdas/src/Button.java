// Pitstop training lesson: Java Basics 5: Lambdas
// Owner: Pitstop | Author: jvaughn818

import java.util.ArrayList;

/**
 * A pretend controller button, like {@code driver.a()} in robot code. You give it code to run when
 * it's pressed, and it runs that code later.
 *
 * <p>Main.java uses it. A real WPILib button (a Trigger) works the same way, except the
 * CommandScheduler checks it every 20 milliseconds instead of your code calling press().
 */
public class Button {
  private final String name;
  // Every lambda handed to onPress, kept so they can all be run later.
  private final ArrayList<Runnable> actions = new ArrayList<>();

  public Button(String name) {
    this.name = name;
  }

  /** Remember some code to run every time this button is pressed. Nothing runs yet. */
  public void onPress(Runnable action) {
    actions.add(action);
  }

  /** Pretend the driver pressed the button: run every action it was given. */
  public void press() {
    System.out.println("[" + name + " pressed]");
    for (Runnable action : actions) {
      action.run();
    }
  }
}
