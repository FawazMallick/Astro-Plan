"""Entry point: wires the five modules together and runs the mission loop.

Loop: user command -> LLM picks a tool call -> safety check ->
      control/sensing executes -> result fed back to LLM -> repeat until done.
"""
from __future__ import annotations

from common.data_types import ToolCall, ToolResult


def run_mission(ui, llm, sensing, control, safety, max_steps: int = 50) -> None:
    command = ui.get_command()            # natural-language mission from the user
    history: list = [command]

    for _ in range(max_steps):
        call: ToolCall = llm.next_action(history)

        if call.name == "finish":
            ui.show("Mission complete.")
            break

        check = safety.check(call, control.get_state(), sensing.detect())
        if not check.approved:
            result = ToolResult(success=False, message=f"Blocked by safety: {check.reason}")
        else:
            result = dispatch(call, sensing, control)

        history.append((call, result))
        ui.show(f"{call.name}({call.args}) -> {result.message}")
    else:
        ui.show("Stopped: step limit reached.")
        control.hover()


def dispatch(call: ToolCall, sensing, control) -> ToolResult:
    """Route a tool call to the module that owns the skill. TODO: fill in skills."""
    raise NotImplementedError(f"No handler for skill '{call.name}' yet")


if __name__ == "__main__":
    # TODO: construct concrete implementations (sim or real) and call run_mission(...)
    pass
