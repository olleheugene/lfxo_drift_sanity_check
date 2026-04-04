# LFXO Drift Sanity Check

### Overview

This firmware provides a quick sanity check of LFXO drift without requiring specialized measurement equipment.

It is designed for quick validation of LFXO timing behavior using internal hardware counters, making it suitable for early-stage testing or environments with limited instrumentation.



### Key Features

* Quick sanity check of LFXO drift
* No external measurement equipment required
* Direct hardware cycle counter comparison (no OS tick dependency)
* Lightweight and easy to integrate



### Assumptions

* The 32 MHz HFXO is assumed to be highly accurate
* Measured results are relative to HFXO accuracy



### Behavior

* A larger configured load capacitance results in a positive (faster) deviation
* A smaller configured load capacitance results in a negative (slower) deviation



### Supported Devices

* Internal load capacitance configuration:
  * Supported only on nRF53 and nRF54 series
* External load capacitance evaluation: 
  * Supported on all nRF series devices



### Requirements

* Tested with NCS v3.2.4
* Tested with nRF54LM20-DK, nRF5340-DK



### Notes

* Includes a fix for the incorrect LFXO internal load capacitance calculation in the nRF54 series
* Intended for sanity check and quick validation, not for precise characterization



### Usage 

1. Configure LFXO settings (internal or external load capacitance) 
2. Compile with NCS (I used v3.2.4 compiler and SDK)
3. Flash the firmware 
4. See the result on Serial terminal such as Teraterm, Minicom, etc...
5. Adjust load capacitance as needed with above no.1~no.4



### Limitations

* Not a replacement for lab-grade measurement equipment
* Accuracy depends on HFXO stability 
* Intended for relative comparison, not absolute calibration