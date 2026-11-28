from rich.console import Console
from rich.panel import Panel


class UI:

    def __init__(self):
        self.console = Console()

    # Input

    def get_command(self):
        return self.console.input("[bold cyan]Mission > [/]")

    # Output

    def show(self, message):
        self.console.print(message)

    def show_step(self, log):  # log: step_log
        color = "green" if log.safety.approved else "red"
        text = f"{log.action}\n-> {log.result}"
        if not log.safety.approved:
            text += f"\n[red]Blocked: {log.safety.reason}[/]"
        self.console.print(Panel(text, title=f"Step {log.step}", border_style=color))

    def show_override(self, reason):  # safety watchdog stopped the drone
        self.console.print(Panel(reason, title="SAFETY STOP", border_style="bold red"))
