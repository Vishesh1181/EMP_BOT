#include <Arduino.h>

// ==============================================================================
// 1. PIN DEFINITIONS (RAMPS 1.4)
// ==============================================================================
const int STEP_PINS[]  = {26, 36, 60, 46, 54};
const int DIR_PINS[]   = {28, 34, 61, 48, 55};
const int EN_PINS[]    = {24, 30, 56, 62, 38};
const int LIMIT_PINS[] = {19, 14, 18, 16, 15}; 

// ==============================================================================
// 2. CONFIGURATION & MEMORY
// ==============================================================================
// Change to 1 or 0 to permanently invert a motor's physical spin direction
const int MOTOR_INVERT[] = { 1,  0,  1,  1,  1 }; 
long targets[5]          = { 0,  0,  0,  0,  0 }; 

// --- HOMING VARIABLES ---
const long ZERO_POSITIONS[5] = {200, -600, -250, 150, 45}; // Rest poses
const int HOMING_DIR[5]      = {1, -1, 1, -1, -1};
int counter[5]               = {0, 0, 0, 0, 0};

// Function Prototype
void ampexecuteInterpolatedMove();
void executeInterpolatedMove();



// ==============================================================================
// 3. HOMING SEQUENCE 
// ==============================================================================
void homing_all_joints() {
  Serial.println("\n[SYSTEM] Initiating Homing Sequence...");
  
  for(int i = 0; i < 5; i++) {
    
    // --- NEW: DYNAMIC HOMING SPEED ---
    // If i == 1 (Joint 2), use 2500. Otherwise, use 3500.
    int homing_delay = (i == 1) ? 2500 : 3500; 
    
    // 1. Set Homing Direction
    digitalWrite(DIR_PINS[i], (HOMING_DIR[i] > 0 ? HIGH : LOW));
    
    // 2. Step until switch is hit
    int loop_closer = 1000;
    while(loop_closer > 0) {
      digitalWrite(STEP_PINS[i], HIGH);
      delayMicroseconds(homing_delay); // Use dynamic delay
      digitalWrite(STEP_PINS[i], LOW);
      delayMicroseconds(homing_delay); // Use dynamic delay

      // Read the physical voltage of the pin! (NC Wiring = HIGH when clicked)
      if(digitalRead(LIMIT_PINS[i]) == HIGH) 
      {
        counter[i] = 0; // Reset memory to 0

        // --- THE BACK-OFF MANEUVER ---
        digitalWrite(DIR_PINS[i], (HOMING_DIR[i] > 0 ? LOW : HIGH)); 
        
        while(digitalRead(LIMIT_PINS[i]) == HIGH) {
          digitalWrite(STEP_PINS[i], HIGH);
          delayMicroseconds(homing_delay);
          digitalWrite(STEP_PINS[i], LOW);
          delayMicroseconds(homing_delay);
        }
        
        for(int b = 0; b < 20; b++) {
          digitalWrite(STEP_PINS[i], HIGH);
          delayMicroseconds(homing_delay);
          digitalWrite(STEP_PINS[i], LOW);
          delayMicroseconds(homing_delay);
        }
       
        break;          // Escape the while loop
      }

      loop_closer--;
    }
  }
  

  int  targets_home[5]  = { 180,  400,  120,  -150, -45 };
  for(int k=0;k<5;k++)
  targets[k]=targets_home[k];

  executeInterpolatedMove();
  Serial.println("[SYSTEM] Homing Sequence Complete.\n");

}


// ==============================================================================
// 4. SETUP
// ==============================================================================
void setup() {
  Serial.begin(115200);

  // Initialize motor and limit switch pins
  for (int i = 0; i < 5; i++) {
    pinMode(EN_PINS[i], OUTPUT); 
    digitalWrite(EN_PINS[i], LOW); 
    
    pinMode(DIR_PINS[i], OUTPUT);
    pinMode(STEP_PINS[i], OUTPUT);
    
    // NC Wiring: Internal pullup active. Pin reads LOW normally, HIGH when clicked.
    pinMode(LIMIT_PINS[i], INPUT_PULLUP);
  }
  
  Serial.println("\n=================================================");
  Serial.println("      DIRECT COMMAND CONTROLLER (NC WIRING)");
  Serial.println("=================================================");
  Serial.println("COMMANDS AVAILABLE:");
  Serial.println(" -> Send targets to move (e.g., j1:200,j2:-500,j3:50)");
  Serial.println(" -> Type 'HOME' to start the homing sequence");
  Serial.println("=================================================\n");
}


// ==============================================================================
// 5. SERIAL COMMAND LISTENER
// ==============================================================================
void loop() {
  if (Serial.available() > 0) {
    delay(10); 
    String input = Serial.readStringUntil('\n');
    input.trim(); 
    input.toLowerCase();

    // -- CHECK FOR HOMING COMMAND --
    if(input == "home") {
      homing_all_joints();
    } 
    // -- CHECK FOR JOINT MOVEMENT COMMANDS --
    else if (input.indexOf("j") != -1) {
      
      // Reset targets for the new command
      for (int i = 0; i < 5; i++) targets[i] = 0;

      // Parse the string for j1:, j2:, etc.
      for (int i = 0; i < 5; i++) {
        String key = "j" + String(i + 1) + ":";
        int idx = input.indexOf(key);
        if (idx != -1) {
          int start = idx + key.length();
          int end = input.indexOf(",", start);
          if (end == -1) end = input.length();
          
          targets[i] = input.substring(start, end).toInt(); 
        }
      }

      executeInterpolatedMove();
    } 
    // -- UNRECOGNIZED COMMAND --
    else {
      Serial.println("[ERROR] Unrecognized command.");
    }
  }
}


// ==============================================================================
// 6. THE PURE BRESENHAM ENGINE
// ==============================================================================
void executeInterpolatedMove(){
  long steps_to_take[5];
  int move_dirs[5];
  long max_steps = 0;
  int master_axis = 0; // NEW: Track which joint is the primary mover

  Serial.println("\n[SYSTEM] Calculating Kinematics...");

  // 1. Calculate absolute steps and set DIR pins dynamically
  for (int i = 0; i < 5; i++) {
    steps_to_take[i] = abs(targets[i]);
    
    move_dirs[i] = (targets[i] > 0) ? 1 : ((targets[i] < 0) ? -1 : 0);

    // Find the longest move for the Master Loop
    if (steps_to_take[i] > max_steps) {
      max_steps = steps_to_take[i];
      master_axis = i; // Save the index of the joint doing the most work
    }

    // Set the physical DIR pin HIGH or LOW based on negative/positive targets
    if (move_dirs[i] != 0) {
      bool movePos = (move_dirs[i] > 0);
      if (MOTOR_INVERT[i] == 1) movePos = !movePos; // Apply physical wire inversions
      digitalWrite(DIR_PINS[i], movePos ? HIGH : LOW);
      
      Serial.print(" -> J"); Serial.print(i + 1); 
      Serial.print(" Target: "); Serial.print(targets[i]);
      Serial.println(movePos ? " (DIR: FORWARD)" : " (DIR: REVERSE)");
    }
  }

  // Safety check: Exit if no movement is commanded
  if (max_steps == 0) {
    Serial.println("[ERROR] No valid steps found.");
    return;
  }

  // --- NEW: DYNAMIC MASTER SPEED ---
  // If Joint 2 (index 1) is the master axis, go fast (2500). Otherwise, go slower (3500).
  int master_delay = (master_axis == 1) ? 2500 : 3500;

  Serial.print("[SYSTEM] Executing Interpolated Move for "); 
  Serial.print(max_steps); 
  Serial.print(" steps at ");
  Serial.print(master_delay);
  Serial.println("us delay...");

  long error_buckets[5] = {0, 0, 0, 0, 0}; 
  bool joint_halted[5] = {false, false, false, false, false};

  // 2. The Master Interpolation Loop
  for (long step  = 0; step < max_steps; step++) {
    
    // --- NC CRASH DETECTION ---
    for (int j = 0; j < 5; j++) {
      if (!joint_halted[j] && steps_to_take[j] > 0 && digitalRead(LIMIT_PINS[j]) == HIGH) {
        joint_halted[j] = true;
        Serial.print("\n[ALARM] EMERGENCY HALT: J"); Serial.print(j+1); Serial.println(" SWITCH TRIGGERED!");
      }
    }

    // --- PULL HIGH ---
    for (int j = 0; j < 5; j++) {
      if (joint_halted[j] || steps_to_take[j] == 0) continue;
      
      error_buckets[j] += steps_to_take[j]; 
      if (error_buckets[j] >= max_steps) {
        digitalWrite(STEP_PINS[j], HIGH); 
      }
    }
    
    delayMicroseconds(master_delay); // Use dynamic delay here

    // --- PULL LOW ---
    for (int j = 0; j < 5; j++) {
      if (joint_halted[j] || steps_to_take[j] == 0) continue;
      
      if (error_buckets[j] >= max_steps) {
        digitalWrite(STEP_PINS[j], LOW);
        error_buckets[j] -= max_steps; 
      }
    }
    
    delayMicroseconds(master_delay); // Use dynamic delay here
  }

  Serial.println("[SYSTEM] Movement Complete. Awaiting next command...\n");
}