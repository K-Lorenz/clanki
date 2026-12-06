<#
.SYNOPSIS
Scans the Waveshare bus or jogs one Feetech ST-3215-C044 on the bench.
.DESCRIPTION
With no arguments, scans COM7 for all unicast IDs at the factory baud rate.
For a jog, connect one unloaded C044 and keep the power cutoff within reach.
Jogging uses single-turn position mode (0) and moves up to about 5 degrees.
.EXAMPLE
.\waveshare_motors.ps1
.EXAMPLE
.\waveshare_motors.ps1 -Jog -Id 1 -Degrees 5 -WhatIf
Checks the live position, voltage, and limits without sending a motion command.
#>
[CmdletBinding(DefaultParameterSetName = 'Scan', SupportsShouldProcess)]
param(
    [string]$Port = 'COM7',
    [ValidateSet(1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400)]
    [int]$Baud = 1000000,
    [Parameter(ParameterSetName = 'Scan')]
    [ValidateRange(0, 253)][int]$LastId = 253,
    [Parameter(Mandatory, ParameterSetName = 'Jog')][switch]$Jog,
    [Parameter(Mandatory, ParameterSetName = 'Jog')]
    [ValidateRange(0, 253)][int]$Id,
    [Parameter(ParameterSetName = 'Jog')]
    [ValidateRange(-5, 5)][double]$Degrees = 5
)

$ErrorActionPreference = 'Stop'

# https://docs.waveshare.com/Servo_Communication_Protocol
function Invoke-ServoInstruction(
    [int]$ServoId, [byte]$Instruction, [byte[]]$Data, [int]$ReplySize
) {
    [byte[]]$body = @($ServoId, ($Data.Count + 2), $Instruction) + $Data
    $checksum = 255 - (($body | Measure-Object -Sum).Sum -band 255)
    [byte[]]$packet = @(255, 255) + $body + @($checksum)

    $serial.DiscardInBuffer()
    $serial.Write($packet, 0, $packet.Length)
    if ($ReplySize -lt 0) { return }

    $maxLength = [Math]::Max([int]$packet[3], ($ReplySize + 2))
    $received = [System.Collections.Generic.List[byte]]::new()
    $timer = [System.Diagnostics.Stopwatch]::StartNew()
    while ($timer.ElapsedMilliseconds -lt 100) {
        try {
            $received.Add([byte]$serial.ReadByte())
        } catch {
            if ($_.Exception.GetBaseException() -is [System.TimeoutException]) { return }
            throw
        }
        while ($received.Count -ge 4) {
            if ($received[0] -ne 255 -or $received[1] -ne 255 -or
                $received[2] -ne $ServoId -or $received[3] -lt 2 -or $received[3] -gt $maxLength) {
                $received.RemoveAt(0)
                continue
            }
            $frameSize = $received[3] + 4
            if ($received.Count -lt $frameSize) { break }

            $frame = $received.GetRange(0, $frameSize).ToArray()
            $received.RemoveRange(0, $frameSize)
            $sum = ($frame[2..($frameSize - 1)] | Measure-Object -Sum).Sum
            if (($sum -band 255) -ne 255 -or $frameSize -ne ($ReplySize + 6) -or
                [BitConverter]::ToString($frame) -eq [BitConverter]::ToString($packet)) {
                continue
            }
            $payload = [byte[]]::new($ReplySize)
            [Array]::Copy($frame, 5, $payload, 0, $ReplySize)
            return [pscustomobject]@{ Status = $frame[4]; Data = $payload }
        }
    }
}

function Read-ServoRegisters([int]$ServoId, [byte]$Address, [byte]$Count) {
    for ($attempt = 0; $attempt -lt 3; $attempt++) {
        $reply = Invoke-ServoInstruction $ServoId 2 @($Address, $Count) $Count
        if ($null -eq $reply) { continue }
        if ($reply.Status) { throw ('Servo {0} reported fault 0x{1:X2}.' -f $ServoId, $reply.Status) }
        return ,([byte[]]@($reply.Data))
    }
    throw "Servo $ServoId gave no reply for register $Address."
}

function Write-ServoRegisters([int]$ServoId, [byte[]]$Data, [bool]$ExpectAck) {
    $replySize = if ($ExpectAck) { 0 } else { -1 }
    $reply = Invoke-ServoInstruction $ServoId 3 $Data $replySize
    if ($ExpectAck -and ($null -eq $reply -or $reply.Status)) {
        throw "Servo $ServoId did not acknowledge a write to register $($Data[0])."
    }
}

function Get-ServoWord([byte[]]$Data, [int]$Offset) {
    return ([int]$Data[$Offset] + 256 * [int]$Data[$Offset + 1])
}

# https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation
function Start-ServoJog {
    [CmdletBinding(SupportsShouldProcess)]
    param([int]$ServoId, [double]$Degrees)

    $counts = [int][Math]::Round($Degrees * 4096 / 360)
    if (!$counts) { throw 'Choose a nonzero movement of at least 0.1 degrees.' }

    $model = Get-ServoWord (Read-ServoRegisters $ServoId 3 2) 0
    if ($model -ne 777) { throw "Servo $ServoId reported model $model. This jog requires an ST3215." }
    $modeAndResolution = Read-ServoRegisters $ServoId 30 4
    if ($modeAndResolution[3] -ne 0 -or $modeAndResolution[0] -ne 1) {
        throw "Servo $ServoId must be in position mode (0) with standard angle resolution."
    }
    $settings = Read-ServoRegisters $ServoId 8 11
    $expectAck = $settings[0] -ne 0
    $min = Get-ServoWord $settings 1
    $max = Get-ServoWord $settings 3
    if ($max -gt 4095 -or $max -le $min) {
        throw "Servo $ServoId must have valid single-turn angle limits."
    }
    $torque = (Read-ServoRegisters $ServoId 40 1)[0]
    $feedback = Read-ServoRegisters $ServoId 56 11
    if ($torque -gt 1 -or $feedback[10] -or (Get-ServoWord $feedback 2)) {
        throw "Servo $ServoId must be idle and in a normal torque state before jogging."
    }
    if ($feedback[6] -lt 50 -or $feedback[6] -gt 84) {
        throw "Servo $ServoId reported voltage outside the C044's 5.0-8.4 V range."
    }
    $start = Get-ServoWord $feedback 0
    $target = $start + $counts
    if ($start -lt $min -or $start -gt $max -or $target -lt $min -or $target -gt $max) {
        throw "Servo $ServoId would leave its configured angle range. Try the other direction."
    }
    if (!$PSCmdlet.ShouldProcess("servo $ServoId", "Move from encoder count $start to $target")) {
        return
    }

    # Phase bit 2 selects steps/s or 50 steps/s per unit. Both values request 100 steps/s.
    $speed = if ($settings[10] -band 4) { 100 } else { 2 }
    $goal = @(41, 5, ($target -band 255), ($target -shr 8), 0, 0, $speed, 0)
    try {
        Write-ServoRegisters $ServoId $goal $expectAck
        if ((Get-ServoWord (Read-ServoRegisters $ServoId 42 2) 0) -ne $target) {
            throw "Servo $ServoId did not accept the requested target."
        }
        if (!$torque -and !(Read-ServoRegisters $ServoId 40 1)[0]) {
            Write-ServoRegisters $ServoId @(40, 1) $expectAck
        }
        $timer = [System.Diagnostics.Stopwatch]::StartNew()
        do {
            Start-Sleep -Milliseconds 50
            $position = Get-ServoWord (Read-ServoRegisters $ServoId 56 2) 0
            if (($position - $start) * $counts -gt 0 -and [Math]::Abs($position - $target) -le 3) {
                $moved = ($position - $start) * 360 / 4096
                'Servo {0} moved {1:0.0} degrees ({2} to {3} counts).' -f $ServoId, $moved, $start, $position
                return
            }
        } while ($timer.ElapsedMilliseconds -lt 2000)
        throw "Servo $ServoId did not reach the requested position."
    } finally {
        if (!$torque) {
            try {
                Write-ServoRegisters $ServoId @(40, 0) $false
                if ((Read-ServoRegisters $ServoId 40 1)[0]) { throw 'Torque is still on.' }
            } catch {
                throw "Servo $ServoId torque-off could not be verified. Use the bench power cutoff."
            }
        }
    }
}

if ($PSCmdlet.ParameterSetName -eq 'Jog' -and !$Jog) { throw 'Use -Jog to request movement.' }
$serial = [System.IO.Ports.SerialPort]::new($Port, $Baud, 'None', 8, 'One')
$serial.ReadTimeout = 35
$serial.WriteTimeout = 100
try {
    $serial.Open()
    if ($Jog) {
        Start-ServoJog $Id $Degrees
    } else {
        $found = 0
        foreach ($servoId in 0..$LastId) {
            $reply = Invoke-ServoInstruction $servoId 1 @() 0
            if ($null -eq $reply) { continue }
            $found++
            try {
                $model = Get-ServoWord (Read-ServoRegisters $servoId 3 2) 0
                $mode = (Read-ServoRegisters $servoId 33 1)[0]
                $voltage = (Read-ServoRegisters $servoId 62 1)[0] / 10
                'ID {0}: model {1}, mode {2}, voltage {3:0.0} V.' -f $servoId, $model, $mode, $voltage
            } catch {
                "ID ${servoId}: ping replied. $($_.Exception.Message)"
            }
        }
        if (!$found) { Write-Warning "No servo replied on $Port at $Baud baud (IDs 0-$LastId)." }
    }
} finally {
    $serial.Dispose()
}
