import logging
from logging import Logger
from pathlib import Path

from alitra import Bounds, Frame, Pose, Position
from PIL import Image, ImageColor, ImageDraw
from robot_interface.models.exceptions.robot_exceptions import RobotMapException
from robot_interface.models.mission.position2d import Position2d
from robot_interface.robot_interface import Polygon

from isar_taurob.config import settings
from isar_taurob.robot.map.taurob_map import TaurobMap
from isar_taurob.robot.taurob_model.taurob_pose import TaurobPose


class MapHandler:
    def __init__(
        self,
        plant_short_name: str = settings.PLANT_SHORT_NAME,
    ) -> None:
        self.logger: Logger = logging.getLogger(settings.LOGGER_NAME)

        here = Path(__file__).parent.resolve()
        map_config_folder_path: Path = Path(
            here.parent.parent.joinpath("./config/maps/" + str.lower(plant_short_name))
        )
        if not map_config_folder_path.is_dir():
            missing_folder_error: str = (
                f"No map config folder found for plant '{plant_short_name}' "
                f"at {map_config_folder_path}. Check ISAR_PLANT_SHORT_NAME."
            )
            self.logger.error(missing_folder_error)
            raise RobotMapException(error_description=missing_folder_error)
        self.maps: list[TaurobMap] = [
            TaurobMap(f) for f in map_config_folder_path.glob("*.json")
        ]

        map_names: list[str] = [_map.name for _map in self.maps]
        self.logger.info(f"Loaded maps: {map_names}")
        if self._check_maps_for_overlap(map_names):
            self.logger.error("Loaded maps are overlapping")

        if len(set(map_names)) != len(map_names):
            error_description: str = "One or more maps has duplicate names"
            self.logger.error(error_description)
            raise RobotMapException(error_description=error_description)

        self.last_used_map: TaurobMap | None = None

    @staticmethod
    def _check_if_cubes_overlap(bounds1, bounds2):
        x1_min, y1_min, z1_min = tuple(min(index) for index in zip(*bounds1))
        x1_max, y1_max, z1_max = tuple(max(index) for index in zip(*bounds1))
        x2_min, y2_min, z2_min = tuple(min(index) for index in zip(*bounds2))
        x2_max, y2_max, z2_max = tuple(max(index) for index in zip(*bounds2))

        if x1_min >= x2_max or x2_min >= x1_max:
            return False
        if y1_min >= y2_max or y2_min >= y1_max:
            return False
        if z1_min >= z2_max or z2_min >= z1_max:
            return False
        return True

    def _check_maps_for_overlap(self, map_names: list[str]) -> bool:
        map_bounds: list[Bounds] = []
        for i in range(len(map_names)):
            map_bounds.append(
                (
                    next(filter(lambda x: x.name == map_names[i], self.maps))
                ).map_asset.bounds
            )

        unpack_bounds = [
            (
                (cube.position1.x, cube.position1.y, cube.position1.z),
                (cube.position2.x, cube.position2.y, cube.position2.z),
            )
            for cube in map_bounds
        ]

        if len(unpack_bounds) <= 1:
            return False

        overlapping = []
        for i in range(len(unpack_bounds)):
            for j in range(i + 1, len(unpack_bounds)):
                bounds1 = unpack_bounds[i]
                bounds2 = unpack_bounds[j]
                if self._check_if_cubes_overlap(bounds1, bounds2):
                    overlapping.append((i, j))
        for overlapping_maps in overlapping:
            self.logger.info(
                f"<{map_names[overlapping_maps[0]]}> overlaps with <{map_names[overlapping_maps[1]]}>"
            )

        is_overlapping = len(overlapping) > 0
        return is_overlapping

    def _select_map_by_name(self, name: str) -> TaurobMap:
        try:
            return next(filter(lambda x: x.name == name, self.maps))
        except StopIteration:
            error_description: str = (
                f"The map '{name}' does not exist in the local map storage"
            )
            self.logger.exception(error_description)
            raise RobotMapException(error_description=error_description)

    def select_map_by_asset_position(self, position: Position) -> TaurobMap:
        if position.frame.name == "robot":
            raise RobotMapException(
                "Position is provided in ambiguous frame 'robot'. Recommend transformed to 'asset' frame."
            )

        for _map in self.maps:
            bounds: Bounds = (
                _map.map_robot.bounds
                if _map.map_robot.bounds
                else _map.map_asset.bounds
            )
            transformed_position: Position = _map.transform.transform_position(
                positions=position, from_=position.frame, to_=bounds.frame
            )
            if bounds.position_within_bounds(transformed_position):
                return _map

        raise RobotMapException(f"The position {position} is not within any maps")

    def transform_pose_to_robot(
        self, pose: Pose, recalculate_map: bool = True
    ) -> TaurobPose:
        """
        Find the correct map corresponding to the given pose and transform the pose to
        this map.
        """
        if recalculate_map or self.last_used_map is None:
            _map = self.select_map_by_asset_position(position=pose.position)
            self.last_used_map = _map
        else:
            _map = self.last_used_map
        transformed_pose: Pose = _map.transform.transform_pose(
            pose=pose, from_=pose.frame, to_=_map.map_robot.frame
        )
        return TaurobPose(
            x=transformed_pose.position.x,
            y=transformed_pose.position.y,
            theta=transformed_pose.orientation.to_euler_array(wrap_angles=True)[0],
            map_name=_map.name,
        )

    def transform_position_to_robot(
        self, position: Position, recalculate_map: bool = False
    ) -> Position:
        if recalculate_map or self.last_used_map is None:
            _map = self.select_map_by_asset_position(position=position)
            self.last_used_map = _map
        else:
            _map = self.last_used_map
        return _map.transform.transform_position(
            positions=position, from_=position.frame, to_=_map.map_robot.frame
        )

    def transform_pose_to_asset(self, pose: TaurobPose) -> Pose:
        _map = self._select_map_by_name(name=pose.map_name)
        return _map.transform.transform_pose(
            pose=pose.to_pose(), from_=pose.to_pose().frame, to_=_map.map_asset.frame
        )

    def select_maps_by_asset_polygon(self, polygon: Polygon) -> list[TaurobMap]:
        if not polygon.positions:
            return []

        asset_frame = Frame("asset")
        applicable_maps: list[TaurobMap] = []
        asset_vertices = [
            Position(p.x, p.y, z, asset_frame)
            for p in polygon.positions
            for z in (polygon.zmin, polygon.zmax)
        ]

        for _map in self.maps:
            bounds: Bounds | None = (
                _map.map_robot.bounds
                if _map.map_robot.bounds
                else _map.map_asset.bounds
            )
            if bounds is None:
                continue

            transformed_vertices = [
                _map.transform.transform_position(
                    positions=v, from_=asset_frame, to_=bounds.frame
                )
                for v in asset_vertices
            ]
            poly_x_min = min(v.x for v in transformed_vertices)
            poly_x_max = max(v.x for v in transformed_vertices)
            poly_y_min = min(v.y for v in transformed_vertices)
            poly_y_max = max(v.y for v in transformed_vertices)
            poly_z_min = min(v.z for v in transformed_vertices)
            poly_z_max = max(v.z for v in transformed_vertices)

            if (
                poly_x_max >= bounds.x_min
                and poly_x_min <= bounds.x_max
                and poly_y_max >= bounds.y_min
                and poly_y_min <= bounds.y_max
                and poly_z_max >= bounds.z_min
                and poly_z_min <= bounds.z_max
            ):
                applicable_maps.append(_map)

        if not applicable_maps:
            self.logger.warning(
                "Exclusion polygon does not overlap any configured maps"
            )

        return applicable_maps

    def transform_polygon_to_robot(self, polygon: Polygon) -> list[tuple[Polygon, str]]:
        applicable_maps = self.select_maps_by_asset_polygon(polygon)
        transformed_polygons: list[tuple[Polygon, str]] = []

        asset_frame = Frame("asset")
        for _map in applicable_maps:
            alitra_positions = [
                Position(p.x, p.y, polygon.zmin, asset_frame) for p in polygon.positions
            ]
            robot_positions = [
                _map.transform.transform_position(
                    positions=p, from_=asset_frame, to_=_map.map_robot.frame
                )
                for p in alitra_positions
            ]

            transformed_z_min = _map.transform.transform_position(
                positions=Position(0.0, 0.0, polygon.zmin, asset_frame),
                from_=asset_frame,
                to_=_map.map_robot.frame,
            ).z
            transformed_z_max = _map.transform.transform_position(
                positions=Position(0.0, 0.0, polygon.zmax, asset_frame),
                from_=asset_frame,
                to_=_map.map_robot.frame,
            ).z

            updated_2d_positions = [Position2d(x=p.x, y=p.y) for p in robot_positions]
            transformed_polygons.append(
                (
                    Polygon(
                        zmin=min(transformed_z_min, transformed_z_max),
                        zmax=max(transformed_z_min, transformed_z_max),
                        positions=updated_2d_positions,
                    ),
                    _map.name,
                )
            )

        return transformed_polygons

    @staticmethod
    def draw_polygon_on_map(
        image: Image.Image,
        polygon: Polygon,
        offset_x: float,
        offset_y: float,
        resolution: float,
    ) -> None:
        if len(polygon.positions) < 3:
            return

        _, height = image.size
        pixel_points = [
            (
                round((p.x - offset_x) / resolution),
                height - 1 - round((p.y - offset_y) / resolution),
            )
            for p in polygon.positions
        ]

        fill = ImageColor.getcolor("black", image.mode)
        draw = ImageDraw.Draw(image)
        draw.polygon(pixel_points, fill=fill)
