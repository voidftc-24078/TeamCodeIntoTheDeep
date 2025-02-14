package org.firstinspires.ftc.teamcode.util

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitUntilCommand

class MoveCommand(toRun: Runnable, boolean: Boolean): SequentialCommandGroup(InstantCommand(toRun), WaitUntilCommand { boolean })