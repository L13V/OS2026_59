package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import java.util.ArrayDeque;
import java.util.Optional;

/** Time-based intake targets and a delayed bed target constrained by BOTH measured intake sides. */
public final class ShootingIntakeMotion {
  public enum State {
    IDLE,
    CLOSING,
    HOLDING_CLOSED,
    EXTENDING,
    FAULT
  }

  public record Config(
      double leftIn,
      double leftOut,
      double rightIn,
      double rightOut,
      double bedDown,
      double bedUp,
      double closeDurationSeconds,
      double bedDelaySeconds,
      double completionTimeoutSeconds) {
    public boolean isConfigured() {
      return Double.isFinite(leftIn)
          && Double.isFinite(leftOut)
          && leftIn != leftOut
          && Double.isFinite(rightIn)
          && Double.isFinite(rightOut)
          && rightIn != rightOut
          && Double.isFinite(bedDown)
          && Double.isFinite(bedUp)
          && bedDown != bedUp
          && Double.isFinite(closeDurationSeconds)
          && closeDurationSeconds > 0.0
          && Double.isFinite(bedDelaySeconds)
          && bedDelaySeconds >= 0.0
          && Double.isFinite(completionTimeoutSeconds)
          && completionTimeoutSeconds > bedDelaySeconds;
    }
  }

  public record Feedback(
      double leftRotations,
      double rightRotations,
      double bedRotations,
      boolean atInAndUp,
      boolean atOutAndDown,
      boolean intakeAtIn,
      boolean intakeAtOut) {
    public Feedback(
        double leftRotations,
        double rightRotations,
        double bedRotations,
        boolean atInAndUp,
        boolean atOutAndDown) {
      this(
          leftRotations,
          rightRotations,
          bedRotations,
          atInAndUp,
          atOutAndDown,
          atInAndUp,
          atOutAndDown);
    }
  }

  public record Targets(double leftRotations, double rightRotations, double bedRotations) {}

  private record Sample(double time, double closure) {}

  private final Config config;
  private final ArrayDeque<Sample> history = new ArrayDeque<>();
  private State state = State.IDLE;
  private String failure = "";
  private double startTime;
  private double startLeft;
  private double startRight;
  private double bedClosure;
  private double lastTime = Double.NEGATIVE_INFINITY;

  public ShootingIntakeMotion(Config config) {
    this.config = config;
  }

  public Optional<Targets> update(boolean shooting, double now, Feedback feedback) {
    if (state == State.FAULT || (state == State.IDLE && !shooting)) return Optional.empty();
    if (!config.isConfigured()
        || !Double.isFinite(now)
        || now < lastTime
        || !Double.isFinite(feedback.leftRotations())
        || !Double.isFinite(feedback.rightRotations())
        || !Double.isFinite(feedback.bedRotations())) {
      abort("Shooting intake calibration or feedback is invalid.");
      return Optional.empty();
    }
    lastTime = now;
    if (shooting && (state == State.IDLE || state == State.EXTENDING)) {
      begin(State.CLOSING, now, feedback);
    } else if (!shooting && (state == State.CLOSING || state == State.HOLDING_CLOSED)) {
      begin(State.EXTENDING, now, feedback);
    }
    if (state == State.HOLDING_CLOSED) return Optional.of(closedTargets());

    boolean closing = state == State.CLOSING;
    double elapsed = now - startTime;
    if (closing && elapsed >= config.closeDurationSeconds() && feedback.atInAndUp()) {
      state = State.HOLDING_CLOSED;
      return Optional.of(closedTargets());
    }
    if (!closing && feedback.atOutAndDown()) {
      state = State.IDLE;
      return Optional.of(new Targets(config.leftOut(), config.rightOut(), config.bedDown()));
    }
    double timeout =
        (closing ? config.closeDurationSeconds() : 0.0) + config.completionTimeoutSeconds();
    if (elapsed > timeout) {
      abort("Intake or belt bed did not complete the shooting move before the timeout.");
      return Optional.empty();
    }

    double leftClosure = fraction(feedback.leftRotations(), config.leftOut(), config.leftIn());
    double rightClosure = fraction(feedback.rightRotations(), config.rightOut(), config.rightIn());
    // Closing: do not raise past the less-retracted side. Opening: do not lower past the
    // less-extended side. This also works when the two motor encoders have opposite signs.
    double measuredClosure =
        closing ? Math.min(leftClosure, rightClosure) : Math.max(leftClosure, rightClosure);
    // Reaching a calibrated endpoint means within the PID tolerances, not exact encoder equality.
    if (closing && feedback.intakeAtIn()) measuredClosure = 1.0;
    if (!closing && feedback.intakeAtOut()) measuredClosure = 0.0;
    history.addLast(new Sample(now, measuredClosure));
    double cutoff = now - config.bedDelaySeconds();
    while (!history.isEmpty() && history.getFirst().time() <= cutoff) {
      bedClosure = history.removeFirst().closure();
    }
    double linkedClosure =
        closing ? Math.min(bedClosure, measuredClosure) : Math.max(bedClosure, measuredClosure);
    double progress = MathUtil.clamp(elapsed / config.closeDurationSeconds(), 0.0, 1.0);
    return Optional.of(
        new Targets(
            closing ? interpolate(startLeft, config.leftIn(), progress) : config.leftOut(),
            closing ? interpolate(startRight, config.rightIn(), progress) : config.rightOut(),
            interpolate(config.bedDown(), config.bedUp(), linkedClosure)));
  }

  public State getState() {
    return state;
  }

  public String getFailure() {
    return failure;
  }

  public boolean isActive() {
    return state != State.IDLE && state != State.FAULT;
  }

  public void cancel() {
    state = State.IDLE;
    failure = "";
    history.clear();
    lastTime = Double.NEGATIVE_INFINITY;
  }

  public void abort(String reason) {
    state = State.FAULT;
    failure = reason;
    history.clear();
  }

  private void begin(State state, double now, Feedback feedback) {
    this.state = state;
    startTime = now;
    startLeft = feedback.leftRotations();
    startRight = feedback.rightRotations();
    bedClosure = fraction(feedback.bedRotations(), config.bedDown(), config.bedUp());
    history.clear();
  }

  private Targets closedTargets() {
    return new Targets(config.leftIn(), config.rightIn(), config.bedUp());
  }

  private static double fraction(double position, double open, double closed) {
    return MathUtil.clamp((position - open) / (closed - open), 0.0, 1.0);
  }

  private static double interpolate(double start, double end, double progress) {
    return start + (end - start) * progress;
  }
}
