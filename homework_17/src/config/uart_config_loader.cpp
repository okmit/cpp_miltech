#include "config/uart_config_loader.h"

void UartConfigLoader::feedAmmo(const dlink::AmmoCfg& cfg)
{
    ammo.name = cfg.name;
    ammo.mass = cfg.mass;
    ammo.drag = cfg.drag;
    ammo.lift = cfg.lift;
    config.ammo_name = ammo.name;
    config.hit_radius = cfg.hitRadius;
    have_ammo_ = true;
}

void UartConfigLoader::feedConfig(const dlink::DroneCfg& cfg)
{
    config.attack_speed = cfg.attackSpeed;
    config.accel_path = cfg.accelerationPath;
    config.angular_speed = cfg.angularSpeed;
    config.turn_threshold = cfg.turnThreshold;
    config.sim_time_step = cfg.timeStep;
    config.time_scale = cfg.timeScale;
    config.physics_time_step = 0.01f;
    config.target_time_step = cfg.timeStep;
    config.array_time_step = 10.0f;
    have_config_ = true;
}

void UartConfigLoader::feedTelemetry(const dlink::Telemetry& telem)
{
    config.altitude = telem.z;
    config.start_pos = {telem.x, telem.y};
    config.initial_dir = telem.dir;
    have_telem_ = true;
}

bool UartConfigLoader::isReady() const
{
    return have_ammo_ && have_config_ && have_telem_;
}

bool UartConfigLoader::load(const std::string& /*config_source*/)
{
    return isReady();
}

const DroneConfig& UartConfigLoader::getConfig() const
{
    return config;
}

const AmmoParams& UartConfigLoader::getAmmoParams() const
{
    return ammo;
}
