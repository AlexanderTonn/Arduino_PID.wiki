> **Wiki navigation:** [Controller Concept](ControllerConcept) · [Header File](HeaderFile) · [Source File](SourceFile) · [API Reference](API-Reference) · [Detailed Calc Flow](DetailedCalcFlow) · [Example Configuration](ExampleConfiguration) · [Recommended Tuning Procedure](RecommendedTuningProcedure) · [Important Notes](ImportantNotes)

---
# Example Configuration

```cpp
#include "pidController.hpp"

PID pid;

void setup()
{
    pid.setDirection(
        PID::Direction::DIRECT);

    pid.setLimits(
        0.0,
        1023.0);

    pid.setSampletime(100);

    pid.setTolerance(2);

    pid.setIntegralActivationRange(10.0);

    pid.setDerivativeFilter(0.5);

    pid.setOutputSlewRate(150.0);

    pid.setTunings(
        5.0,    // Kp
        0.3,    // Ki
        2.0);   // Kd
}
```

Example control loop:

```cpp
void loop()
{
    const double setpoint = 100.0;
    const double actual = readProcessValue();

    const double output =
        pid.calc(
            setpoint,
            actual);

    applyControllerOutput(output);
}
```

---
