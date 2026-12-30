#include "main.h"

#include "subsystems.hpp"
extern pros::Rotation rotation3(-5);
pros::Rotation lift_sensor(-9);
pros::Rotation lift_sensor0(1);

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-19, -10},  // Left Chassis Ports (negative port will reverse it!)
    {8, 20},     // Right Chassis Ports (negative port will reverse it!)

    16,    // IMU Port
    3.25,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    360);  // Wheel RPM = cartridge * (motor gear / wheel gear)

// Uncomment the trackers you're using here!
// - `8` and `9` are smart ports (making these negative will reverse the sensor)
//  - you should get positive values on the encoders going FORWARD and RIGHT------------------------------
// - `2.75` is the wheel diameter
// - `4.0` is the distance from the center of the wheel to the center of the robot
// ez::tracking_wheel horiz_tracker(8, 2.75, 4.0);  // This tracking wheel is perpendicular to the drive wheels
// ez::tracking_wheel vert_tracker(9, 2.75, 4.0);   // This tracking wheel is parallel to the drive wheels

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  // chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  // chassis.odom_tracker_left_set(&vert_tracker);

  chassis.opcontrol_drive_activebrake_set(0.2);  // Sets the active brake kP. We recommend ~2.  0 will disable.

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);  // Enables modifying the controller curve with buttons on the joysticks

  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add({
      //     {"Drive\n\nDrive forward and come back", },
      // {"Drive\n\nDrive forward and come back", baba},
      // {"Drive\n\nDrive forward and come back", sagred},
      //{"Drive\n\nDrive forward and come back", sagred},
      //{"Skills Auto\n\n1 Min Autonomous Skills", Skills_Auto},
      //     {"Drive\n\nDrive forward and come back", solred},
       {"Drive\n\nDrive forward and come back", sagredeneme},
      /* {"Drive\n\nDrive forward and come back", turn_example},
       {"Turn\n\nTurn 3 times.", drive_example},
       {"Drive and Turn\n\nDrive forward, turn, come back", drive_and_turn},
       {"Drive and Turn\n\nSlow down during drive", wait_until_change_speed},
       {"Swing Turn\n\nSwing in an 'S' curve", swing_example},
       {"Motion Chaining\n\nDrive forward, turn, and come back, but blend everything together :D", motion_chaining},
       {"Combine all 3 movements", combining_movements},
       {"Interference\n\nAfter driving forward, robot performs differently if interfered or not", interfered_example},
       {"Simple Odom\n\nThis is the same as the drive example, but it uses odom instead!", odom_drive_example},
       {"Pure Pursuit\n\nGo to (0, 30) and pass through (6, 10) on the way.  Come back to (0, 0)", odom_pure_pursuit_example},
       {"Pure Pursuit Wait Until\n\nGo to (24, 24) but start running an intake once the robot passes (12, 24)", odom_pure_pursuit_wait_until_example},
       {"Boomerang\n\nGo to (0, 24, 45) then come back to (0, 0, 0)", odom_boomerang_example},
       {"Boomerang Pure Pursuit\n\nGo to (0, 24, 45) on the way to (24, 24) then come back to (0, 0, 0)", odom_boomerang_injected_pure_pursuit_example},
       {"Measure Offsets\n\nThis will turn the robot a bunch of times and calculate your offsets for your tracking wheels.", measure_offsets},*/
  });
  rotation3.reset_position();

  garib.tare_position();
  ah.exit_condition_set(80, 50, 300, 150, 500, 500);
  liftPID.exit_condition_set(80, 50, 300, 150, 500, 500);
  lift_sensor.reset_position();
  l_lift.tare_position();
  liftPID.exit_condition_set(80, 50, 300, 150, 500, 500);
  kalkac.tare_position();
  lift_sensor0.reset_position();
  liftPID0.exit_condition_set(80, 50, 300, 150, 500, 500);
  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

void lift_task0() {
  pros::delay(2000);  // Set EZ-Template calibrate before this function starts running
  while (true) {
    set_lift0(liftPID0.compute(lift_sensor0.get_position() / 100));

    pros::delay(ez::util::DELAY_TIME);
  }
}

pros::Task Lift_Task0(lift_task0);
void lift_task() {
  pros::delay(2000);  // Set EZ-Template calibrate before this function starts running
  while (true) {
    set_lift(liftPID.compute(lift_sensor.get_position() / 100));

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task Lift_Task(lift_task);  // Create the task, this will cause the function to start running

void gorev() {
  pros::delay(2000);  // Set EZ-Template calibrate before this function starts running
  while (true) {
    set_lifthm(ah.compute(rotation3.get_position() / 100));

    pros::delay(ez::util::DELAY_TIME);
  }
}

pros::Task Lift_Task3(gorev);
/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  // . . .
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

int aracc = 0;
bool arac = false;
void aradaKaldipressed() {
  arac = true;
  aracc++;
  if (aracc % 2 == 0) {
    arac = false;
  }
}
void kurtarici() {
  static int zamanla = -1;
  if (zamanla == -1) {
    zamanla = pros::millis();
  }
  setİntakeorta(-127);
  setİntake2(127);
  if (pros::millis() - zamanla > 350) {
    setİntakeorta(0);
    setİntake2(0);
    arac = false;
    aracc++;
    zamanla = -1;
  }
}

int numer1 = 0;
bool goOn1 = false;
void piston1() {
  numer1++;
  if (numer1 % 2 == 1) {
    goOn1 = true;
  } else {
    goOn1 = false;
  }
}
int numer2 = 0;
bool goOn2 = false;
void piston2() {
  numer2++;
  if (numer2 % 2 == 1) {
    goOn2 = true;
  } else {
    goOn2 = false;
  }
}
int numer3 = 0;
bool goOn3 = false;
void piston3() {
  numer3++;
  if (numer3 % 2 == 1) {
    goOn3 = true;
  } else {
    goOn3 = false;
  }
}
/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);    // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency

  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
   - avoid wheel slip
   - avoid wheelies
   - avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */

  ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
}

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        // If we're on the first blank page...
        if (ez::as::page_blank_is_on(0)) {
          // Display X, Y, and Theta
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  // Don't override the top Page line

          // Display all trackers that are being used
          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
bool intake3_180_aktif = false;
pros::Task ezScreenTask(ez_screen_task);
bool her = false;
int her0 = 0;
int her1 = 0;

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    /*if (master.get_digital_new_press(DIGITAL_X))
      chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }*/

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}
int togglesayar = 0;
bool sayici = false;
bool x_takip_aktif = false;
bool x_acik_mi = false;  // X'in o an açık mı kapalı mı olduğunu aklında tutar
/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  // This is preference to what you like to drive on

  while (true) {
    if (lift_sensor.get_position() / 100 > 500) {
      chassis.drive_brake_set(MOTOR_BRAKE_COAST);
    } else {
      chassis.drive_brake_set(MOTOR_BRAKE_BRAKE);
    }
    // chassis.opcontrol_tank();  // Tank control
    // chassis.opcontrol_arcade_standard(ez::SPLIT);   // Standard split arcade
    // chassis.opcontrol_arcade_standard(ez::SINGLE);  // Standard single arcade
    // chassis.opcontrol_arcade_flipped(ez::SPLIT);    // Flipped split arcade
    // chassis.opcontrol_arcade_flipped(ez::SINGLE);   // Flipped single arcade
    // LIFT 0 KONTROLLERİ (RIGHT VE DOWN)
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      liftPID0.target_set(350);
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      liftPID0.target_set(0);
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      liftPID0.target_set(310);
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
      togglesayar += 180;
      ah.target_set(togglesayar);
    }
    /*intake3.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
  rotation3.reset_position();
  setİntake3(127);
  intake3_180_aktif = true;
}

if (intake3_180_aktif && std::abs(rotation3.get_position()) >= 18000) {
  setİntake3(0);
  intake3_180_aktif = false;
}*/
    ez_template_extras();
    chassis.opcontrol_tank();  // Tank control

    // ==========================================
    // 1. BLOK: R1 ve R2 TUŞLARI (Limitli ve Yumuşak Kontrol)
    // ==========================================

    double lift_derece = lift_sensor.get_position() / 100.0;

    // ==========================================
    // L2 TUŞU OTOMATİK DİZİLİM DEĞİŞKENLERİ
    // ==========================================
    static bool l2_dizilim_aktif = false;
    static int l2_asama = 0;
    static double eski_konum = 0;
    static uint32_t l2_zamanlayici = 0;

    // ==========================================
    // 1. L2 MAKRO BAŞLATICI (Sadece 300 dereceden yüksekse başlar ki yere çarpmasın)
    // ==========================================
    /*if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
        if (!l2_dizilim_aktif && lift_derece > 190) {
            l2_dizilim_aktif = false;
            l2_asama = 0;
            eski_konum = lift_derece;             // Şu anki konumu kaydet
            liftPID.target_set(eski_konum - 200); // 300 derece aşağı inme komutu ver
        }
    }*/

    // ==========================================
    // 2. MANUEL KONTROLLER (R1, R2, L1 ve Normal L2)
    // Sadece L2 makrosu ÇALIŞMIYORKEN aktif olurlar, böylece çakışma olmaz!
    // ==========================================
    if (1) {
      // --- INTAKE MANUEL KONTROL (L1 ve L2) ---
      if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        setİntakeorta(-127);
      } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        // Eğer asansör 300'den alçaktaysa makro çalışamaz, bu yüzden L2 normal bas-çalıştır tuşu olur
        if (lift_sensor.get_position() / 100 > 300) {
          liftPID.target_set(300);
          if (lift_sensor.get_position() / 100 <= 300) {
            setİntakeorta(127);
          }
        } else {
          setİntakeorta(127);
        }
      } else {
        setİntakeorta(0);
      }

      // --- ASANSÖR MANUEL KONTROL (R1 ve R2) ---
      if (master.get_digital(DIGITAL_R1)) {
        double yeni_hedef = liftPID.target_get() + 20;
        if (yeni_hedef > 1850) {
          yeni_hedef = 1850;
        }  // Üst Limit
        liftPID.target_set(yeni_hedef);
      } else if (master.get_digital(DIGITAL_R2)) {
        double yeni_hedef = liftPID.target_get() - 20;
        if (yeni_hedef < 0) {
          yeni_hedef = 0;
        }  // Alt Limit
        liftPID.target_set(yeni_hedef);
      }
    }

    // ==========================================
    // 3. ARKA PLANDA ÇALIŞAN L2 GÖREV YÖNETİCİSİ
    // (Robotu dondurmaz, milisaniye takibi yapar)
    // ==========================================
    /*if (l2_dizilim_aktif) {

         if (l2_asama == 1) {
             // AŞAMA 1: Asansörün hedefe inmesini bekle
             if (lift_derece <= eski_konum - 180) {
                 setİntakeorta(127);              // İntake'i tam güç çalıştır
                 l2_zamanlayici = pros::millis(); // Kronometreyi başlat
                 l2_asama = 2;                    // İkinci aşamaya geç
             }
         }
         else if (l2_asama == 2) {
             // AŞAMA 2: İntake çalışırken 560 milisaniye bekle
             if (pros::millis() - l2_zamanlayici >= 200) {
                 setİntakeorta(0);               // İntake'i durdur
                 liftPID.target_set(eski_konum); // Asansörü baştaki eski konumuna yukarı yolla

                 l2_asama = 3;                   // Üçüncü aşamaya (yukarı varmasını beklemeye) geç
             }
         }
         else if (l2_asama == 3) {
             // AŞAMA 3: Asansörün yukarı çıkmasını bekle
             // Sürtünme payı için hedefe 15 derece kala işlemi onaylıyoruz ki takılıp kalmasın
             if (std::abs(lift_derece - eski_konum) >= 20) {
                 liftPID0.target_set(480);       // Asansör yukarı vardı, şimdi kalkacı 480'e gönder!

                 l2_dizilim_aktif = false;       // Görev bitti, R1/R2 gibi diğer tuşları serbest bırak
                 l2_asama = 0;
             }
         }
     }*/
    // ==========================================
    // 3. BLOK: PİSTON VE LİFT TUŞLARI (Y, X, B, A)
    // ==========================================
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      liftPID.target_set(0);
      piston1();
      if (goOn1 == true) {
        clamp1.set_value(true);
      }
    }

    // Anlık asansör derecesi

    // ==========================================
    // 3. BLOK: PİSTON VE LİFT TUŞLARI (X, Y, B, A)
    // ==========================================

    // X TUŞU KONTROLÜ

    // ==========================================
    // X TUŞU KONTROLÜ (Aç / Kapat Mantığı)
    // ==========================================
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      liftPID.target_set(250);

      // x_acik_mi = !x_acik_mi; // Tuşa her basıldığında durumu tersine çevir (Açıksa kapat, kapalıysa aç)

      /*if (x_acik_mi == true) {
          // 1. DURUM: X'e basıldı ve sistem AÇILDI (Yukarı Çıkış)
          liftPID.target_set(300);
          x_takip_aktif = true; // 220'yi geçince kalkacı kaldırması için takibi başlat
      }
      else {
          // 2. DURUM: X'e tekrar basıldı ve sistem KAPANDI (Aşağı İniş ve Sıfırlama)
          liftPID.target_set(0);
          liftPID0.target_set(0);
          x_takip_aktif = false; // Çıkış iptal olduğu için takibi de kapat ki yolda arıza çıkarmasın
      }*/
    }

    // X TUŞUNUN SENSÖR TAKİBİ (Sadece yukarı çıkarken çalışır)
    if (x_takip_aktif) {
      if (lift_derece > 220) {
        liftPID0.target_set(350);  // Kalkacı tetikle
        x_takip_aktif = false;     // İşlem bitti, takibi kapat
      }
    }

    // Y, B, A TUŞLARI...
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      liftPID.target_set(0);
      piston1();
      if (goOn1 == true) {
        clamp1.set_value(true);
      }
    }
    // ... (diğer tuşların olduğu gibi kalabilir)

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      liftPID.target_set(1850);
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      liftPID.target_set(1000);
      piston3();
      if (goOn3 == true) {
        clamp3.set_value(true);
      } else {
        clamp3.set_value(false);
      }
    }

    pros::delay(ez::util::DELAY_TIME);  // İşlemcinin donmaması için şart!
  }  // While döngüsü kapanışı
}