"""Read the cell's Modbus registers, and optionally write the robot word.

Usage:
    python modbus_check.py <plc-ip>            read only
    python modbus_check.py <plc-ip> <value>    write <value> to HR0, then read

Register map (see docs/io_list later):
    HR0  robot -> PLC  bit0 RobotReady  bit1 PickComplete  bit2 RobotFault
    IR0  PLC -> robot  bit0 PartReady   bit1 StartCycle    bit2 FaultReset
    IR1  PLC -> robot  part count
"""
import sys

from pymodbus.client import ModbusTcpClient

ROBOT_BITS = ["RobotReady", "PickComplete", "RobotFault"]
PLC_BITS = ["PartReady", "StartCycle", "FaultReset"]


def show(name, word, bit_names):
    on = [n for i, n in enumerate(bit_names) if word >> i & 1]
    print(f"{name} = {word:5d}  {', '.join(on) or '(none set)'}")


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    host = sys.argv[1]

    client = ModbusTcpClient(host, port=502, timeout=3)
    if not client.connect():
        sys.exit(f"Could not connect to {host}:502")
    try:
        if len(sys.argv) == 3:
            result = client.write_register(0, int(sys.argv[2]))
            if result.isError():
                sys.exit(f"Write HR0 failed: {result}")

        hr = client.read_holding_registers(0, count=1)
        ir = client.read_input_registers(0, count=2)
        if hr.isError() or ir.isError():
            sys.exit(f"Read failed: HR={hr} IR={ir}")

        show("HR0 (robot->PLC)", hr.registers[0], ROBOT_BITS)
        show("IR0 (PLC->robot)", ir.registers[0], PLC_BITS)
        print(f"IR1 part count = {ir.registers[1]}")
    finally:
        client.close()


if __name__ == "__main__":
    main()
