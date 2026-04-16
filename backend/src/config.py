from pydantic_settings import BaseSettings, SettingsConfigDict


class Settings(BaseSettings):
    model_config = SettingsConfigDict(env_prefix="PICKLEPUMP_", env_file=".env")

    reefnet_ws_url: str = "ws://127.0.0.1:9001/ws/reefnet"
    reefnet_client_id: str = "pickle-pump-backend"
    reefnet_auth_token: str = ""
    reefnet_connect_timeout_s: float = 10.0
    reefnet_ping_interval_s: float = 10.0
    reefnet_ping_timeout_s: float = 10.0
    reefnet_recv_timeout_s: float = 30.0
    reefnet_reconnect_base_delay_s: float = 1.0
    reefnet_reconnect_max_delay_s: float = 30.0


settings = Settings()
