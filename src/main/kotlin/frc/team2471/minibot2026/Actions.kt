package frc.team2471.minibot2026

import edu.wpi.first.wpilibj2.command.Command
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.units.inches

fun score(): Command = runCommand(Elevator, Intake) {
    Elevator.heightSetpoint = 20.0.inches
    Intake.currentState = Intake.State.SPITTING
}.finallyRun { stow() }

fun intake(): Command = runCommand(Elevator, Intake) {
    Elevator.heightSetpoint = 0.0.inches
    Intake.currentState = Intake.State.INTAKING
}.finallyRun { stow() }

fun stow() {
    Intake.currentState = Intake.State.OFF
    Elevator.heightSetpoint = 0.0.inches
}