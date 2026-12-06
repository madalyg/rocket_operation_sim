/**
 * @file Spacecraft.hpp
 * @brief Rocket vehicle state properties and variable mass propulsion system.
 * @author Madaly G
 * @date 2026-09-10
 * 
 * @reference Bate, R. R., Mueller, D. D., & White, J. E. (1971). "Fundamentals of Astrodynamics", Dover Publications. Ch. 1 (Rocket Equation).
 * @reference Niskanen, S. (2013). "OpenRocket Technical Documentation", Section 3.2: Thrust Vectoring & Throttle Constraints.
 */

#pragma once
#include "Vector3D.hpp"

class Spacecraft {
    private:
        //Kinematic state vectors
        Vector3D position; //meters (m) relative to the landing pad
        Vector3D velocity; //(m/s)
        Vector3D acceleration; //(m/s^2)

        //Mass properties
        double dry_mass; //kg (mass without fuel)
        double fuel_mass; //kg

        //Propulsion system properties
        double max_thrust; //(N)
        double min_throttle; //0.0 to 1.0 (percentage of max thrust)
        double isp; //(s) specific impulse, efficiency of the engine

        double drag_coefficient; // Dimensionless
        double cross_sectional_area; // (m^2)

        //Actuator state
        double current_throttle; //0.0 to 1.0
        Vector3D thrust_direction; //Normalized direction vector

        // Residual fuel at or below this is an empty tank for both command and mass updates
        static constexpr double fuel_empty_kg = 1.0e-3;
        void shutdown_thruster();

    public:
        //Constructor
        Spacecraft(double dry_mass, double fuel_mass, double max_thrust, double min_throttle, double isp, double dc, double area);

        //Getters
        Vector3D get_position() const { return position; }
        Vector3D get_velocity() const { return velocity; }
        Vector3D get_acceleration() const { return acceleration; }
        double get_total_mass() const { return dry_mass + fuel_mass; }
        double get_fuel_mass() const { return fuel_mass; }
        double get_dc() const { return drag_coefficient; }
        double get_area() const { return cross_sectional_area; }

        //Setters
        void set_state(const Vector3D& pos, const Vector3D& vel);

        //Flight commands
        void command_thruster(double throttle_request, const Vector3D& direction_request); //Return the throttle and direction to the propulsion system

        //Physics update commands
        Vector3D calculate_thrust_force() const;
        void update_mass(double dt);
        void update_kinematics(const Vector3D& next_pos, const Vector3D& next_vel, const Vector3D& next_accel);
};
