package org.firstinspires.ftc.teamcode.builder

import com.arcrobotics.ftclib.command.CommandBase
import com.arcrobotics.ftclib.command.Subsystem


class CommandBuilder {
    private var name: String = "UnnamedCommand"
    private var subsystem: String = "Ungrouped"
    private val requirements = mutableSetOf<Subsystem>()

    private var initializeBlock: (() -> Unit)? = null
    private var executeBlock: (() -> Unit)? = null
    private var endBlock: ((Boolean) -> Unit)? = null
    private var isFinishedBlock: (() -> Boolean)? = null

    fun name(name: String) {
        this.name = name
    }

    fun subsystem(subsystem: String) {
        this.subsystem = subsystem
    }

    fun requires(vararg subsystems: Subsystem) {
        requirements.addAll(subsystems)
    }

    fun onInitialize(block: () -> Unit) {
        initializeBlock = block
    }

    fun onExecute(block: () -> Unit) {
        executeBlock = block
    }

    fun onEnd(block: (interrupted: Boolean) -> Unit) {
        endBlock = block
    }

    fun isFinished(block: () -> Boolean) {
        isFinishedBlock = block
    }

    fun build(): CommandBase {
        return object : CommandBase() {
            init {
                setName(name)
                setSubsystem(subsystem)
                addRequirements(*requirements.toTypedArray())
            }

            override fun initialize() {
                initializeBlock?.invoke()
            }

            override fun execute() {
                executeBlock?.invoke()
            }

            override fun end(interrupted: Boolean) {
                endBlock?.invoke(interrupted)
            }

            override fun isFinished(): Boolean {
                return isFinishedBlock?.invoke() ?: false
            }
        }
    }
}

fun cmd(block: CommandBuilder.() -> Unit): CommandBase {
    return CommandBuilder().apply(block).build()
}