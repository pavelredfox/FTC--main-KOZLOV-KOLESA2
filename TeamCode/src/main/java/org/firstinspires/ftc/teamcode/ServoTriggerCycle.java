package org.firstinspires.ftc.teamcode;

/** Один импульс позиционного серво курка; обратная связь положения не предполагается. */
public final class ServoTriggerCycle {
    public enum State { IDLE, PRESS, RETURN, COOLDOWN, FAULT }
    private final long pressNs, returnNs, cooldownNs;
    private State state = State.RETURN;
    private long phaseStart;
    private boolean previousFire;
    private String fault = "";

    public ServoTriggerCycle(long pressNs, long returnNs, long cooldownNs) {
        if (pressNs <= 0 || returnNs <= 0 || cooldownNs <= 0) throw new IllegalArgumentException("Servo timings");
        this.pressNs = pressNs; this.returnNs = returnNs; this.cooldownNs = cooldownNs;
    }

    public void update(long now, boolean fire, boolean ready, boolean permitted) {
        boolean pressed = fire && !previousFire;
        previousFire = fire; // Раннее нажатие не сохраняется в очередь.
        if (state == State.FAULT) return;
        if (state == State.PRESS && !permitted) {
            state = State.FAULT;
            fault = "Shot cancelled; trigger released. Release LT/A, then Y";
            return;
        }
        switch (state) {
            case IDLE:
                if (pressed && ready && permitted) { state = State.PRESS; phaseStart = now; }
                break;
            case PRESS:
                if (now - phaseStart >= pressNs) { state = State.RETURN; phaseStart = now; }
                break;
            case RETURN:
                if (now - phaseStart >= returnNs) { state = State.COOLDOWN; phaseStart = now; }
                break;
            case COOLDOWN:
                if (now - phaseStart >= cooldownNs) state = State.IDLE;
                break;
            default: break;
        }
    }

    public boolean pressing() { return state == State.PRESS; }
    public boolean busy() { return state == State.PRESS || state == State.RETURN; }
    public State state() { return state; }
    public String fault() { return fault; }
    public void reset(long now, boolean fireHeld) {
        state = State.RETURN; phaseStart = now; previousFire = fireHeld; fault = "";
    }
}
