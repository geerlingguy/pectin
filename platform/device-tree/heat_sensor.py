"""Heat warnings for apps, through the device tree entry a Mac has for them.

It starts Apple's AppleSMCSensorDispatcher, which reads the listed keys from the
SMC driver at that interval in milliseconds. thermalmonitord tells apps from there.
"""


def add_heat_sensor(tree):
    node = "/device-tree/arm-io/smc-tempsensor"
    tree.put(node, "compatible", b"smc-tempsensor\0")
    tree.put(node, "device_type", b"smctempsensor\0")
    tree.put(node, "sensor", b"mTPL")
    tree.put_u32(node, "timerInterval", 1000)
