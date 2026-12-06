package frc.team2471.minibot2026

import com.ctre.phoenix6.controls.DutyCycleOut
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.GravityTypeValue
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.onlyRunWhileFalse
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.g
import org.team2471.frc.lib.hardware.ctre.inverted
import org.team2471.frc.lib.hardware.ctre.motionMagic
import org.team2471.frc.lib.hardware.ctre.p
import org.team2471.frc.lib.hardware.ctre.s
import org.team2471.frc.lib.hardware.ctre.sensorToMechanismRatio
import org.team2471.frc.lib.math.round
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asInches
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.inchesPerSecond
import kotlin.compareTo

object Elevator: SubsystemBase("Elevator") {
    val motor = TalonFX(Talons.ELEVATOR)

    var heightSetpoint = 0.0.inches
        set(value) {
            if (disableElevator) {
                motor.setControl(VoltageOut(0.0))
                println("Elevator Disabled. Home")
            } else {
                field = value.coerceIn(0.0.inches, 25.0.inches)
                motor.setControl(PositionVoltage(field.asInches))
                println("Setting Elevator to ${field.asInches.round(2)}")
            }
        }


    var disableElevator = true

    val scoringHeight get() = startingScoringHeight + scoringHeightOffset

    val startingScoringHeight = 5.0.inches
    var scoringHeightOffset = 0.0.inches
    val CONE_STACK_HEIGHT = 0.7.inches
    val intakeHeight = 0.0.inches

    init {
        motor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)
            brakeMode()
            sensorToMechanismRatio(5.397769911)
            inverted(true)
            s(0.2, StaticFeedforwardSignValue.UseClosedLoopSign)
            p(20.0)
        }
    }


    val timer = Timer()
    fun zeroElevator(): Command = sequenceCommand(
        runOnceCommand {
            println("Going into zero elevator")
        },
        runOnceCommand(Elevator) {
            println("Homing Elevator")
            disableElevator = true
            timer.restart()
        },
        runCommand(Elevator) {
            println("Moving Down")
            motor.setControl(DutyCycleOut(-0.2))
        }.onlyRunWhileFalse {motor.velocity.valueAsDouble.inchesPerSecond.absoluteValue() < 0.05.inchesPerSecond && timer.get() > 1.0}.finallyRun {
            motor.setPosition(0.0)
            motor.setControl(DutyCycleOut(0.0))
            disableElevator = false
            println("Elevator Homing Finished")
        }
    )

    fun aim() {
        heightSetpoint = startingScoringHeight + scoringHeightOffset
    }
}