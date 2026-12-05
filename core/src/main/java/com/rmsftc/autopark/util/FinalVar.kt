package com.rmsftc.autopark.util

internal class FinalVar(defaultValue: Double) {
    var value: Double = defaultValue
        private set

    private var isSet: Boolean = false

    fun set(newValue: Double) {
        if (isSet) {
            throw IllegalStateException("FinalVar can only be set once")
        }
        value = newValue
        isSet = true
    }
}