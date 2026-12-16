"""Plan which Pixhawk 6X output pin drives each rotor: MAIN first, then AUX, otherwise an error."""

MAIN_OUTPUTS = 8
AUX_OUTPUTS = 8
MAX_MOTOR_FUNCTIONS = 12  # PX4 output functions Motor1..Motor12
MOTOR_FUNCTION_BASE = 101


def plan_motor_outputs(
    n_rotors: int, *, main_outputs: int = MAIN_OUTPUTS, aux_outputs: int = AUX_OUTPUTS,
) -> list[dict[str, object]]:
    """Return rotor i -> output assignment. Raises ValueError when the board cannot drive every rotor."""
    if n_rotors < 1:
        raise ValueError("At least one rotor is required")
    if n_rotors > MAX_MOTOR_FUNCTIONS:
        raise ValueError(f"PX4 provides {MAX_MOTOR_FUNCTIONS} motor functions; {n_rotors} rotors cannot be assigned")
    if n_rotors > main_outputs + aux_outputs:
        raise ValueError(f"{n_rotors} rotors exceed the {main_outputs} MAIN + {aux_outputs} AUX outputs available")
    plan = []
    for i in range(n_rotors):
        group, channel = ("MAIN", i + 1) if i < main_outputs else ("AUX", i - main_outputs + 1)
        plan.append({
            "rotor": i + 1,
            "function": f"Motor {i + 1}",
            "output": f"{group} {channel}",
            "param": f"PWM_{group}_FUNC{channel}",
            "value": MOTOR_FUNCTION_BASE + i,
        })
    return plan
