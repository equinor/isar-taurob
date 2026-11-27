import logging

from azure.storage.blob import BlobServiceClient, ContainerClient
from isar.storage.storage_interface import StorageException
from robot_interface.models.exceptions.robot_exceptions import RobotAPIException

from isar_taurob.config import settings


class BlobStorage:
    def __init__(self) -> None:
        self.logger = logging.getLogger("taurob-blob-storage")
        self._container_client_data: ContainerClient | None = None
        self._container_name: str = settings.ASSET_SHORT_NAME

    def _get_or_create_container_client(self) -> ContainerClient:
        if self._container_client_data is None:
            self._container_client_data = self._get_container_client(
                settings.BLOB_STORAGE_CONNECTION_STRING,
            )
        return self._container_client_data

    def _get_container_client(self, storage_connection_string: str) -> ContainerClient:

        if not storage_connection_string:
            raise RuntimeError("BlobStorage connection string is Empty or None")

        try:
            blob_service_client = BlobServiceClient.from_connection_string(
                storage_connection_string
            )
        except (StorageException, ValueError) as e:
            self.logger.error("Unable to retrieve blob service client. Error: %s", e)
            raise

        container_client: ContainerClient = blob_service_client.get_container_client(
            self._container_name
        )

        if not container_client.exists():
            raise RuntimeError(
                f"The configured blob container {self._container_name} does not exist"
            )
        return container_client

    def download_navigation_map(
        self, map_name: str
    ) -> tuple[bytes, float, float, float]:
        try:
            container_client = self._get_or_create_container_client()
            blob_client = container_client.get_blob_client(f"{map_name}.png")
            download_stream = blob_client.download_blob()
            data = download_stream.readall()
            metadata: dict[str, str] = download_stream.properties.metadata or {}
        except Exception as e:
            self.logger.error(
                "An unexpected error occurred while downloading map %s for container %s: %s",
                map_name,
                self._container_name,
                e,
            )
            raise StorageException from e

        try:
            offset_x = float(metadata.get("offsetx", 0))
            offset_y = float(metadata.get("offsety", 0))
            resolution = float(metadata.get("resolution", 0.02))
        except (KeyError, TypeError, ValueError) as e:
            raise RobotAPIException(
                error_description=f"Invalid or missing navigation map metadata for {map_name}: {e}"
            ) from e

        return data, offset_x, offset_y, resolution
