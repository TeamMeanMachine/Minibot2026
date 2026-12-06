package frc.team2471.minibot2026

import com.ctre.phoenix6.controls.DutyCycleOut
import edu.wpi.first.wpilibj2.command.Command
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.onlyRunWhileFalse
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asInches
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.inchesPerSecond

fun score(): Command = runCommand(Elevator, Intake) {
    Intake.currentState = Intake.State.SPITTING
}.finallyRun {
    Elevator.scoringHeightOffset += 1.0.inches
    Intake.currentState = Intake.State.OFF
//    stow()
}

fun intake(): Command = runCommand(Elevator, Intake) {
    Elevator.heightSetpoint = 0.75.inches
    Intake.currentState = Intake.State.INTAKING
}.finallyRun {
    stow()
}

fun stow() {
    Intake.currentState = Intake.State.HOLDING
    Elevator.heightSetpoint = 0.75.inches
}