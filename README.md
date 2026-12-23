# MISUX: a suitcase that follows you

A carry-on suitcase with motorised wheels that follows its owner, built as a two-person final project at CETI, a technical school in Guadalajara, Mexico. Finished in June 2019.

<p>
  <img src="images/front.jpg" height="320" alt="Front of the suitcase, with a large motorised wheel on each side">
  <img src="images/back.jpg" height="320" alt="Back of the suitcase, with the ultrasonic sensor panel and the wheels">
</p>

## How it works

1. A phone sends its GPS position to the suitcase over Bluetooth.
2. The suitcase compares that with its own GPS position to work out which way to go.
3. A motion sensor (gyroscope, accelerometer and magnetometer) tells it which way it is facing.
4. An Arduino Mega drives the two rear wheels, turning towards the owner and then moving forward.
5. An ultrasonic sensor looks for obstacles within 30 cm, and the suitcase turns until the way is clear.

## What we learned

**Bluetooth signal strength did not work for finding the owner.** Our first design used three Bluetooth modules to estimate distance. One at a time, the signal changed with distance. With all three running together, the readings no longer showed which module was closest. We switched to GPS.

**GPS worked, with limits.** Outdoors it was accurate to about 2 to 2.5 metres. Indoors it was less reliable. A new direction took about 10 seconds to arrive.

**The accelerometer was too noisy to measure speed.** We counted wheel turns with optical sensors instead.

If we did it again, we would add a camera, so the suitcase could see its owner and the space around it.

## Main parts

| Part | Job |
| --- | --- |
| Arduino Mega 2560 | Runs the program |
| NEO-6M GPS module | Finds the suitcase's position |
| HC-05 Bluetooth module | Talks to the phone |
| MPU-9250 motion sensor | Finds the direction it is facing |
| HC-SR04 ultrasonic sensor | Detects obstacles |
| VNH2SP30 dual motor driver, two 12 V motors | Move the suitcase |
| 14.8 V lithium polymer battery | Power, sized for two hours of use |

The design targets were a walking speed of 5 km/h and a total weight of 10 kg.

## What is in this repository

| File | What it is |
| --- | --- |
| [MISUX.ino](MISUX.ino) | The first version: Bluetooth distance, obstacle avoidance, motors and battery lights |
| [angulo_quaternion.ino](angulo_quaternion.ino) | Used in the later version: compass heading and wheel speed |
| [Connection diagram](Conexion%20Diagram%20MISUX.jpg) | How the parts are wired |
| [Full report](MALETA_INTELIGENTE_SEGUIDORA_DE_USUARIO.pdf) | Design, calculations, tests and results (in Spanish) |

**The code here is incomplete.** The main program for the GPS version and the Android app are not included, so these files will not build into the finished suitcase. They are here to show how the parts worked. Comments are in a mix of Spanish and English.

## Credits

Built by Lázaro Fabricio Torres Orozco and Ricardo Del Río. Our technical adviser was Sebastián Alberto Jiménez Pérez.

Most of `angulo_quaternion.ino` comes from [Kris Winer's MPU-9250 example](https://github.com/kriswiner/MPU9250), shared under the Beerware licence, including its Mahony and Madgwick filters. We added the compass correction for Guadalajara and the wheel speed code.
