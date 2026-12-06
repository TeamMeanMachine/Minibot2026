package frc.team2471.minibot2026

import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj.Alert
import edu.wpi.first.wpilibj.GenericHID
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.team2471.frc.lib.control.LoopLogger
import org.team2471.frc.lib.control.MeanCommandXboxController
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.dPad
import org.team2471.frc.lib.math.deadband
import org.team2471.frc.lib.math.normalize
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asRotationsPerSecond
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.rotationsPerSecond

object OI: SubsystemBase("OI") {
    val driverController = MeanCommandXboxController(0)
    val operatorController = MeanCommandXboxController(1)

    val deadbandDriver = 0.08
    val deadbandOperator = 0.1

    val driveTranslationX: Double
        get() = driverController.leftY.deadband(deadbandDriver)

    val driveTranslationY: Double
        get() = driverController.leftX.deadband(deadbandDriver)

    val rawDriveTranslation: Translation2d
        get() {
            val translation = Translation2d(driveTranslationX, driveTranslationY)
            return if (translation.norm > 1.0) {
                translation.normalize()
            } else {
                translation
            }
        }

    val driveRotation: Double
        get() = -driverController.rightX.deadband(deadbandDriver)

    val driveLeftTrigger: Double
        get() = driverController.leftTriggerAxis

    val driveLeftTriggerFullPress: Boolean
        get() = driverController.leftTriggerAxis > 0.95

    val driveRightTrigger: Double
        get() = driverController.rightTriggerAxis

    val driveRightTriggerFullPress: Boolean
        get() = driverController.rightTriggerAxis > 0.95

    val operatorLeftTrigger: Double
        get() = operatorController.leftTriggerAxis

    val operatorLeftY: Double
        get() = operatorController.leftY.deadband(deadbandOperator)

    val operatorLeftX: Double
        get() = operatorController.leftX.deadband(deadbandOperator)

    val operatorRightTrigger: Double
        get() = operatorController.rightTriggerAxis

    val operatorRightX: Double
        get() = operatorController.rightX.deadband(deadbandOperator)

    val operatorRightY: Double
        get() = operatorController.rightY.deadband(deadbandOperator)

    private val driverNotConnectedAlert: Alert = Alert("DRIVER JOYSTICK DISCONNECTED", Alert.AlertType.kError)
    private val operatorNotConnectedAlert: Alert = Alert("OPERATOR JOYSTICK DISCONNECTED", Alert.AlertType.kError)
    private val driverDebouncer = Debouncer(0.05)
    private val operatorDebouncer = Debouncer(0.05)



    init {
        println("inside OI init")
        // Default command, normal field-relative drive
        Drive.defaultCommand = runCommand(Drive){ Drive.joystickDrive() }

        driverController.leftBumper().whileTrue(intake())
        driverController.rightTrigger().whileTrue(score())
        driverController.a().onTrue(runOnceCommand { stow() })
        driverController.x().onTrue(Elevator.zeroElevator())
        driverController.rightBumper().onTrue(runOnceCommand { Elevator.aim() })

        driverController.povUp().onTrue(runOnceCommand {
            Elevator.scoringHeightOffset += Elevator.CONE_STACK_HEIGHT * 2.0
            Elevator.aim()
        })
        driverController.povDown().onTrue(runOnceCommand {
            Elevator.scoringHeightOffset -= Elevator.CONE_STACK_HEIGHT * 2.0
            Elevator.aim()
        })


    }

    override fun periodic()
    {
        LoopLogger.record("b4 OI piodc")
        driverNotConnectedAlert.set(driverDebouncer.calculate(driverController.isConnected))
        operatorNotConnectedAlert.set(operatorDebouncer.calculate(operatorController.isConnected))

        driverController.setRumble(GenericHID.RumbleType.kRightRumble,
            if (Intake.currentState == Intake.State.INTAKING && Intake.velocity > 1.0.rotationsPerSecond) {
                0.02
            } else {
                0.0
            }
        )

        LoopLogger.record("OI piodc")
    }
}