**Requirement to add to the program:**

1. Interrupt Service Routine (ISR):
    
 - Implement your own ISR for the start button. 
 - The attachInterrupt() function is allowed for this purpose.
 - Remember that attachInterrupt() only works with specific digital pins. Recommend pin selections for this.
 - Refer to this table for guidance: Arduino Reference –  [attachInterrupt()](https://docs.arduino.cc/language-reference/en/functions/external-interrupts/attachInterrupt/)
   
2. 1-minute Delay Requirement:
 - For the 1-minute delay, you are allowed to use the millis() function.
 - Refer to this example for guidance: [Blink Without Delay Example](https://docs.arduino.cc/built-in-examples/digital/BlinkWithoutDelay/)
   - OFF - Initial ISR state, wait until button is pressed to turn ON; LED on pin 48 is on
   - ON - After button is pressed toggle blue led off and turn on green LED o pin 49 to on
   - Other LED states (need functions for these)
     - YELLOW pin 50 flash as warning when angle is out of range, don't stop just give warining flash.
     - RED pin 51 - turn on when fatal error occurs, will required button (pin 18) to reset and home arm (turn to blue LED state)

3. Create a mermaid diagram based on existing code. (use readme.md for reference)

4. Remove the the startDelayStarted and STATE_START_DELAY calls. Remove the time delay when setup() begins, the new feature is when all is initalized, the program will wait unitl the interupt state (startRequested) is activate with the button first press. This will toggle the joysticks to be active and the LED states will change as follows, BLUE for startup/wait for button press and toggle to GREEN when the button is activated. Similuating and on/off switch. Make necessary logic changes to also detect if another button action is pressed, if this happens and the current state is active, this will stop all joystick movements and put the state in wait with BLUE led and wait for the button to be pressed again to activate joysticks and led to GREEN. 