-- PC B MySQL 8.4 structure only. Use an empty, isolated database.

/*!40101 SET @OLD_CHARACTER_SET_CLIENT=@@CHARACTER_SET_CLIENT */;
/*!40101 SET @OLD_CHARACTER_SET_RESULTS=@@CHARACTER_SET_RESULTS */;
/*!40101 SET @OLD_COLLATION_CONNECTION=@@COLLATION_CONNECTION */;
/*!50503 SET NAMES utf8mb4 */;
/*!40103 SET @OLD_TIME_ZONE=@@TIME_ZONE */;
/*!40103 SET TIME_ZONE='+00:00' */;
/*!40014 SET @OLD_UNIQUE_CHECKS=@@UNIQUE_CHECKS, UNIQUE_CHECKS=0 */;
/*!40014 SET @OLD_FOREIGN_KEY_CHECKS=@@FOREIGN_KEY_CHECKS, FOREIGN_KEY_CHECKS=0 */;
/*!40101 SET @OLD_SQL_MODE=@@SQL_MODE, SQL_MODE='NO_AUTO_VALUE_ON_ZERO' */;
/*!40111 SET @OLD_SQL_NOTES=@@SQL_NOTES, SQL_NOTES=0 */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `dining_table` (
  `table_id` bigint NOT NULL AUTO_INCREMENT,
  `code` varchar(10) DEFAULT NULL,
  `location_id` bigint NOT NULL,
  `seats` int NOT NULL,
  `status` enum('AVAILABLE','ASSIGNED','IN_USE','CLEANING') NOT NULL DEFAULT 'AVAILABLE',
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`table_id`),
  KEY `location_id` (`location_id`),
  CONSTRAINT `dining_table_ibfk_1` FOREIGN KEY (`location_id`) REFERENCES `location` (`location_id`),
  CONSTRAINT `chk_dining_table_seats` CHECK ((`seats` in (2,4)))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='테이블';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `event_log` (
  `log_id` bigint NOT NULL AUTO_INCREMENT,
  `entity` enum('VISIT','TABLE','ORDER','TASK','ROBOT','INCIDENT') NOT NULL,
  `entity_id` varchar(30) NOT NULL,
  `from_state` varchar(30) DEFAULT NULL,
  `to_state` varchar(30) DEFAULT NULL,
  `actor` enum('ENTRANCE_UI','TABLE_UI','ADMIN_UI','ORDER_MANAGER','WORKFLOW','AI_SERVER','AMR','ARM') NOT NULL,
  `message` varchar(500) DEFAULT NULL,
  `detail` json DEFAULT NULL,
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `detail_encrypted` blob,
  `message_encrypted` blob,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`log_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='운영 이력';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_event_log_source` BEFORE INSERT ON `event_log` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `food_unit` (
  `food_unit_id` bigint NOT NULL AUTO_INCREMENT,
  `order_item_id` bigint NOT NULL,
  `unit_no` int NOT NULL,
  `status` varchar(30) NOT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`food_unit_id`),
  UNIQUE KEY `order_item_id` (`order_item_id`,`unit_no`),
  CONSTRAINT `food_unit_ibfk_1` FOREIGN KEY (`order_item_id`) REFERENCES `order_item` (`order_item_id`),
  CONSTRAINT `food_unit_chk_1` CHECK ((`unit_no` >= 1))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='개별 음식';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_food_unit_source` BEFORE INSERT ON `food_unit` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.order_item_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM order_item WHERE order_item_id=NEW.order_item_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `incident` (
  `incident_id` bigint NOT NULL AUTO_INCREMENT,
  `source` enum('DEVICE_ERROR','ADMIN_STOP') NOT NULL,
  `robot_id` varchar(20) NOT NULL,
  `task_id` bigint DEFAULT NULL,
  `order_id` bigint DEFAULT NULL,
  `error_code` varchar(30) DEFAULT NULL,
  `error_message` varchar(500) DEFAULT NULL,
  `failed_state` varchar(30) DEFAULT NULL,
  `admin_choice` enum('RETRY','STOP') DEFAULT NULL,
  `result` enum('RESUME','REASSIGN','CANCELED') DEFAULT NULL,
  `occurred_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `resolved_at` datetime(3) DEFAULT NULL,
  `error_message_encrypted` blob,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`incident_id`),
  KEY `robot_id` (`robot_id`),
  KEY `task_id` (`task_id`),
  KEY `order_id` (`order_id`),
  CONSTRAINT `incident_ibfk_1` FOREIGN KEY (`robot_id`) REFERENCES `robot` (`robot_id`),
  CONSTRAINT `incident_ibfk_2` FOREIGN KEY (`task_id`) REFERENCES `task` (`task_id`),
  CONSTRAINT `incident_ibfk_3` FOREIGN KEY (`order_id`) REFERENCES `orders` (`order_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='오류·복구 기록';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_incident_source` BEFORE INSERT ON `incident` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `location` (
  `location_id` bigint NOT NULL AUTO_INCREMENT,
  `code` varchar(20) DEFAULT NULL,
  `name` varchar(50) NOT NULL,
  `x` double NOT NULL,
  `y` double NOT NULL,
  `yaw` double NOT NULL,
  `type` varchar(30) DEFAULT NULL,
  PRIMARY KEY (`location_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='로봇 이동 지점';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `menu` (
  `menu_id` bigint NOT NULL AUTO_INCREMENT,
  `name` varchar(50) NOT NULL,
  `cook_type` varchar(30) DEFAULT NULL,
  `price` decimal(10,2) NOT NULL,
  `is_available` tinyint(1) NOT NULL DEFAULT '1',
  `image_url` varchar(2048) DEFAULT NULL COMMENT '메뉴이미지 주소',
  PRIMARY KEY (`menu_id`),
  CONSTRAINT `menu_chk_1` CHECK ((`price` >= 0)),
  CONSTRAINT `menu_chk_2` CHECK ((`is_available` in (0,1)))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='메뉴';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `order_item` (
  `order_item_id` bigint NOT NULL AUTO_INCREMENT,
  `order_id` bigint NOT NULL,
  `menu_id` bigint NOT NULL,
  `quantity` int NOT NULL,
  `unit_price` decimal(10,2) NOT NULL,
  `subtotal` decimal(12,2) NOT NULL,
  `ready_at` datetime(3) DEFAULT NULL,
  `serve_task_id` bigint DEFAULT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`order_item_id`),
  KEY `order_id` (`order_id`),
  KEY `menu_id` (`menu_id`),
  CONSTRAINT `order_item_ibfk_1` FOREIGN KEY (`order_id`) REFERENCES `orders` (`order_id`),
  CONSTRAINT `order_item_ibfk_2` FOREIGN KEY (`menu_id`) REFERENCES `menu` (`menu_id`),
  CONSTRAINT `order_item_chk_1` CHECK ((`quantity` >= 1)),
  CONSTRAINT `order_item_chk_2` CHECK ((`unit_price` >= 0)),
  CONSTRAINT `order_item_chk_3` CHECK ((`subtotal` = (`quantity` * `unit_price`)))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='주문 항목';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_order_item_source` BEFORE INSERT ON `order_item` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.order_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM orders WHERE order_id=NEW.order_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `order_request` (
  `order_request_id` bigint NOT NULL AUTO_INCREMENT,
  `visit_id` bigint NOT NULL,
  `order_id` bigint DEFAULT NULL,
  `request_key` varchar(100) NOT NULL,
  `input_hash` char(64) NOT NULL,
  `status` varchar(30) NOT NULL,
  `response_result` json DEFAULT NULL,
  `requested_at` datetime NOT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`order_request_id`),
  UNIQUE KEY `visit_id` (`visit_id`,`request_key`),
  UNIQUE KEY `order_id` (`order_id`),
  CONSTRAINT `order_request_ibfk_1` FOREIGN KEY (`visit_id`) REFERENCES `visit` (`visit_id`),
  CONSTRAINT `order_request_ibfk_2` FOREIGN KEY (`order_id`) REFERENCES `orders` (`order_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='주문 요청';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_order_request_source` BEFORE INSERT ON `order_request` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.order_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM orders WHERE order_id=NEW.order_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `orders` (
  `order_id` bigint NOT NULL AUTO_INCREMENT,
  `visit_id` bigint NOT NULL,
  `table_id` bigint NOT NULL,
  `status` enum('ORDERED','COOKING','READY','SERVING','ARRIVED','COMPLETED','ON_HOLD','CANCELED') NOT NULL DEFAULT 'ORDERED',
  `hold_from_status` enum('ORDERED','COOKING','READY','SERVING','ARRIVED') DEFAULT NULL,
  `received_by` enum('CUSTOMER','AUTO') DEFAULT NULL,
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `completed_at` datetime(3) DEFAULT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`order_id`),
  KEY `visit_id` (`visit_id`),
  KEY `table_id` (`table_id`),
  CONSTRAINT `orders_ibfk_1` FOREIGN KEY (`visit_id`) REFERENCES `visit` (`visit_id`),
  CONSTRAINT `orders_ibfk_2` FOREIGN KEY (`table_id`) REFERENCES `dining_table` (`table_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='주문';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_orders_source` BEFORE INSERT ON `orders` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.visit_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM visit WHERE visit_id=NEW.visit_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `robot` (
  `robot_id` varchar(20) NOT NULL,
  `type` enum('AMR','ARM') NOT NULL,
  `cook_type` enum('FRY','WOK') DEFAULT NULL,
  `state` enum('IDLE','E_STOP','TO_ENTRANCE','GUIDING','PAUSED','ARRIVED','RETURNING','CHARGING','TO_PICKUP','QUEUED','DOCKED','SERVING','PICK_CHICKEN','FRYING','WAIT_TIMER','LIFT_AND_DRAIN','PICK_INGREDIENTS','STIR_FRYING','PLATING','ON_HANDOFF','RETRY','LOADING','TO_COLLECT','COLLECTING','TO_DISH_RETURN','UNLOADING') NOT NULL DEFAULT 'IDLE',
  `home_location_id` bigint DEFAULT NULL,
  `pose_x` double DEFAULT NULL,
  `pose_y` double DEFAULT NULL,
  `pose_yaw` double DEFAULT NULL,
  `battery_pct` int DEFAULT NULL,
  `is_charging` tinyint(1) DEFAULT NULL,
  `last_seen_at` datetime(3) DEFAULT NULL,
  PRIMARY KEY (`robot_id`),
  KEY `home_location_id` (`home_location_id`),
  CONSTRAINT `robot_ibfk_1` FOREIGN KEY (`home_location_id`) REFERENCES `location` (`location_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='로봇';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `robot_latest` (
  `data_source` enum('REAL','SIM') NOT NULL,
  `robot_id` varchar(20) NOT NULL,
  `run_id` varchar(128) NOT NULL,
  `observed_at_utc` datetime(3) NOT NULL,
  `state` varchar(64) NOT NULL,
  `battery_pct` double DEFAULT NULL,
  `is_charging` tinyint(1) DEFAULT NULL,
  PRIMARY KEY (`data_source`,`robot_id`),
  CONSTRAINT `robot_latest_chk_1` CHECK ((`data_source` in (_utf8mb4'REAL',_utf8mb4'SIM'))),
  CONSTRAINT `robot_latest_chk_2` CHECK ((`battery_pct` between 0 and 100))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='Latest online ROS state per source, observation time in UTC';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `schema_version` (
  `version` int NOT NULL,
  `description` varchar(200) NOT NULL,
  `applied_at` datetime NOT NULL,
  PRIMARY KEY (`version`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='DB 버전';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `system_config` (
  `config_key` varchar(50) NOT NULL,
  `value` decimal(10,3) DEFAULT NULL,
  `unit` varchar(10) NOT NULL,
  `description` varchar(200) NOT NULL,
  `updated_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3) ON UPDATE CURRENT_TIMESTAMP(3),
  PRIMARY KEY (`config_key`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='기준값';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `task` (
  `task_id` bigint NOT NULL AUTO_INCREMENT,
  `task_type` enum('GUIDE','COOK','SERVE','COLLECT') NOT NULL,
  `state` enum('GUIDE_REQ','GUIDE_PENDING','GUIDE_EXCEPTION','COOK_TASK','SERVE_REQ','SERVE_PENDING','ON_HOLD','RECOVERY_WAIT','CHECK','RESUME','CANCEL_TASK','REASSIGN','CANCELED','COLLECT_REQ','COLLECT_PENDING') NOT NULL,
  `hold_from_state` enum('GUIDE_REQ','COOK_TASK','SERVE_REQ','RESUME','COLLECT_REQ') DEFAULT NULL,
  `robot_id` varchar(20) DEFAULT NULL,
  `visit_id` bigint DEFAULT NULL,
  `order_item_id` bigint DEFAULT NULL,
  `order_id` bigint DEFAULT NULL,
  `food_unit_id` bigint DEFAULT NULL,
  `reassigned_from_task_id` bigint DEFAULT NULL,
  `work_key` varchar(100) NOT NULL,
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `assigned_at` datetime(3) DEFAULT NULL,
  `finished_at` datetime(3) DEFAULT NULL,
  `active_robot_id` varchar(20) GENERATED ALWAYS AS ((case when ((`finished_at` is null) and (`state` <> _utf8mb4'CANCELED')) then `robot_id` else NULL end)) STORED,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`task_id`),
  UNIQUE KEY `work_key` (`work_key`),
  UNIQUE KEY `reassigned_from_task_id` (`reassigned_from_task_id`),
  UNIQUE KEY `active_robot_id` (`active_robot_id`),
  KEY `robot_id` (`robot_id`),
  KEY `visit_id` (`visit_id`),
  KEY `order_item_id` (`order_item_id`),
  KEY `order_id` (`order_id`),
  KEY `food_unit_id` (`food_unit_id`),
  CONSTRAINT `task_ibfk_1` FOREIGN KEY (`robot_id`) REFERENCES `robot` (`robot_id`),
  CONSTRAINT `task_ibfk_2` FOREIGN KEY (`visit_id`) REFERENCES `visit` (`visit_id`),
  CONSTRAINT `task_ibfk_3` FOREIGN KEY (`order_item_id`) REFERENCES `order_item` (`order_item_id`),
  CONSTRAINT `task_ibfk_4` FOREIGN KEY (`order_id`) REFERENCES `orders` (`order_id`),
  CONSTRAINT `task_ibfk_5` FOREIGN KEY (`food_unit_id`) REFERENCES `food_unit` (`food_unit_id`),
  CONSTRAINT `task_ibfk_6` FOREIGN KEY (`reassigned_from_task_id`) REFERENCES `task` (`task_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='임무';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_task_source` BEFORE INSERT ON `task` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `task_dispatch` (
  `dispatch_id` bigint NOT NULL AUTO_INCREMENT,
  `task_id` bigint NOT NULL,
  `dispatch_no` int NOT NULL,
  `dispatched_at` datetime(3) DEFAULT NULL,
  `result` varchar(30) DEFAULT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`dispatch_id`),
  UNIQUE KEY `task_id` (`task_id`,`dispatch_no`),
  CONSTRAINT `task_dispatch_ibfk_1` FOREIGN KEY (`task_id`) REFERENCES `task` (`task_id`),
  CONSTRAINT `task_dispatch_chk_1` CHECK ((`dispatch_no` >= 1))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='임무 발송';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_task_dispatch_source` BEFORE INSERT ON `task_dispatch` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.task_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM task WHERE task_id=NEW.task_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `task_execution` (
  `execution_id` bigint NOT NULL AUTO_INCREMENT,
  `task_id` bigint NOT NULL,
  `parent_execution_id` bigint DEFAULT NULL,
  `attempt_no` int DEFAULT NULL,
  `action_goal_id` char(36) DEFAULT NULL,
  `execution_purpose` varchar(30) NOT NULL,
  `status` varchar(30) NOT NULL,
  `result` json DEFAULT NULL,
  `started_at` datetime(3) DEFAULT NULL,
  `ended_at` datetime(3) DEFAULT NULL,
  `observed_at` datetime(3) DEFAULT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`execution_id`),
  UNIQUE KEY `task_id` (`task_id`,`execution_id`),
  UNIQUE KEY `task_id_3` (`task_id`,`attempt_no`),
  UNIQUE KEY `action_goal_id` (`action_goal_id`),
  KEY `task_id_2` (`task_id`,`parent_execution_id`),
  CONSTRAINT `task_execution_ibfk_1` FOREIGN KEY (`task_id`) REFERENCES `task` (`task_id`),
  CONSTRAINT `task_execution_ibfk_2` FOREIGN KEY (`task_id`, `parent_execution_id`) REFERENCES `task_execution` (`task_id`, `execution_id`),
  CONSTRAINT `task_execution_chk_1` CHECK ((((`parent_execution_id` is null) and (`attempt_no` is not null) and (`attempt_no` >= 1)) or ((`parent_execution_id` is not null) and (`attempt_no` is null))))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='임무 실행';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_task_execution_source` BEFORE INSERT ON `task_execution` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.task_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM task WHERE task_id=NEW.task_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `task_receipt` (
  `task_id` bigint NOT NULL,
  `input_hash` char(64) NOT NULL,
  `received_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `result` varchar(30) NOT NULL,
  `response_result` json DEFAULT NULL,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`task_id`),
  CONSTRAINT `task_receipt_ibfk_1` FOREIGN KEY (`task_id`) REFERENCES `task` (`task_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='임무 수신';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_task_receipt_source` BEFORE INSERT ON `task_receipt` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
                IF NEW.task_id IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM task WHERE task_id=NEW.task_id AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
SET @saved_cs_client     = @@character_set_client;
/*!50503 SET character_set_client = utf8mb4 */;
/*!50001 CREATE VIEW `v_order_progress` AS SELECT 
 1 AS `order_id`,
 1 AS `table_id`,
 1 AS `order_status`,
 1 AS `item_count`,
 1 AS `food_count`,
 1 AS `ready_count`,
 1 AS `loaded_count`*/;
SET character_set_client = @saved_cs_client;
SET @saved_cs_client     = @@character_set_client;
/*!50503 SET character_set_client = utf8mb4 */;
/*!50001 CREATE VIEW `v_robot_board` AS SELECT 
 1 AS `robot_id`,
 1 AS `type`,
 1 AS `cook_type`,
 1 AS `robot_state`,
 1 AS `battery_pct`,
 1 AS `is_charging`,
 1 AS `pose_x`,
 1 AS `pose_y`,
 1 AS `pose_yaw`,
 1 AS `last_seen_at`,
 1 AS `task_id`,
 1 AS `task_type`,
 1 AS `task_state`*/;
SET character_set_client = @saved_cs_client;
SET @saved_cs_client     = @@character_set_client;
/*!50503 SET character_set_client = utf8mb4 */;
/*!50001 CREATE VIEW `v_table_board` AS SELECT 
 1 AS `table_id`,
 1 AS `seats`,
 1 AS `table_status`,
 1 AS `visit_id`,
 1 AS `party_size`,
 1 AS `visit_status`,
 1 AS `active_order_count`*/;
SET character_set_client = @saved_cs_client;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `vision_result` (
  `result_id` bigint NOT NULL AUTO_INCREMENT,
  `task_id` bigint NOT NULL,
  `robot_id` varchar(20) NOT NULL,
  `kind` enum('FOLLOW_CHECK','DONENESS') NOT NULL,
  `decision` varchar(20) NOT NULL,
  `confidence` decimal(5,4) DEFAULT NULL,
  `model_version` varchar(50) DEFAULT NULL,
  `detail` json DEFAULT NULL,
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `detail_encrypted` blob,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`result_id`),
  KEY `task_id` (`task_id`),
  KEY `robot_id` (`robot_id`),
  CONSTRAINT `vision_result_ibfk_1` FOREIGN KEY (`task_id`) REFERENCES `task` (`task_id`),
  CONSTRAINT `vision_result_ibfk_2` FOREIGN KEY (`robot_id`) REFERENCES `robot` (`robot_id`),
  CONSTRAINT `vision_result_chk_1` CHECK ((`confidence` between 0 and 1)),
  CONSTRAINT `vision_result_chk_2` CHECK ((((`kind` = _utf8mb4'FOLLOW_CHECK') and (`decision` in (_utf8mb4'NEAR',_utf8mb4'FAR',_utf8mb4'LOST'))) or ((`kind` = _utf8mb4'DONENESS') and (`decision` in (_utf8mb4'DONE',_utf8mb4'UNDERCOOKED')))))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='AI 판단 결과';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_vision_result_source` BEFORE INSERT ON `vision_result` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `visit` (
  `visit_id` bigint NOT NULL AUTO_INCREMENT,
  `party_size` int NOT NULL,
  `request_key` varchar(100) NOT NULL,
  `queue_no` int DEFAULT NULL,
  `table_id` bigint DEFAULT NULL,
  `status` enum('CHECK_IN','WAITING','ASSIGNED','IN_USE','END_OF_USE') NOT NULL DEFAULT 'CHECK_IN',
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `ended_at` datetime(3) DEFAULT NULL,
  `active_table_id` bigint GENERATED ALWAYS AS ((case when (`status` in (_utf8mb4'ASSIGNED',_utf8mb4'IN_USE')) then `table_id` else NULL end)) STORED,
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`visit_id`),
  UNIQUE KEY `uq_visit_request_key` (`request_key`),
  UNIQUE KEY `active_table_id` (`active_table_id`),
  KEY `table_id` (`table_id`),
  CONSTRAINT `visit_ibfk_1` FOREIGN KEY (`table_id`) REFERENCES `dining_table` (`table_id`),
  CONSTRAINT `visit_chk_1` CHECK ((`party_size` between 1 and 4)),
  CONSTRAINT `visit_chk_2` CHECK (((`status` not in (_utf8mb4'ASSIGNED',_utf8mb4'IN_USE')) or (`table_id` is not null)))
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='손님 그룹';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_visit_source` BEFORE INSERT ON `visit` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!40101 SET @saved_cs_client     = @@character_set_client */;
/*!50503 SET character_set_client = utf8mb4 */;
CREATE TABLE `web_request` (
  `operation` varchar(24) CHARACTER SET ascii COLLATE ascii_bin NOT NULL,
  `request_key` varchar(128) CHARACTER SET utf8mb4 COLLATE utf8mb4_bin NOT NULL,
  `request_hash` binary(32) NOT NULL,
  `response` json DEFAULT NULL,
  `operation_id` char(36) CHARACTER SET ascii COLLATE ascii_bin DEFAULT NULL,
  `operation_result` json DEFAULT NULL,
  `created_at` datetime(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  `data_source` enum('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN' COMMENT 'UNKNOWN = unverified historical origin',
  PRIMARY KEY (`operation`,`request_key`),
  UNIQUE KEY `operation_id` (`operation_id`)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_0900_ai_ci COMMENT='관리자 조작 요청';
/*!40101 SET character_set_client = @saved_cs_client */;
/*!50003 SET @saved_cs_client      = @@character_set_client */ ;
/*!50003 SET @saved_cs_results     = @@character_set_results */ ;
/*!50003 SET @saved_col_connection = @@collation_connection */ ;
/*!50003 SET character_set_client  = utf8mb4 */ ;
/*!50003 SET character_set_results = utf8mb4 */ ;
/*!50003 SET collation_connection  = utf8mb4_0900_ai_ci */ ;
/*!50003 SET @saved_sql_mode       = @@sql_mode */ ;
/*!50003 SET sql_mode              = 'ONLY_FULL_GROUP_BY,STRICT_TRANS_TABLES,NO_ZERO_IN_DATE,NO_ZERO_DATE,ERROR_FOR_DIVISION_BY_ZERO,NO_ENGINE_SUBSTITUTION' */ ;
DELIMITER ;;
/*!50003 CREATE*/ /*!50003 TRIGGER `tag_web_request_source` BEFORE INSERT ON `web_request` FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            
          END */;;
DELIMITER ;
/*!50003 SET sql_mode              = @saved_sql_mode */ ;
/*!50003 SET character_set_client  = @saved_cs_client */ ;
/*!50003 SET character_set_results = @saved_cs_results */ ;
/*!50003 SET collation_connection  = @saved_col_connection */ ;
/*!50001 DROP VIEW IF EXISTS `v_order_progress`*/;
/*!50001 SET @saved_cs_client          = @@character_set_client */;
/*!50001 SET @saved_cs_results         = @@character_set_results */;
/*!50001 SET @saved_col_connection     = @@collation_connection */;
/*!50001 SET character_set_client      = utf8mb4 */;
/*!50001 SET character_set_results     = utf8mb4 */;
/*!50001 SET collation_connection      = utf8mb4_0900_ai_ci */;
/*!50001 CREATE ALGORITHM=UNDEFINED */
/*!50013 SQL SECURITY INVOKER */
/*!50001 VIEW `v_order_progress` AS select `o`.`order_id` AS `order_id`,`o`.`table_id` AS `table_id`,`o`.`status` AS `order_status`,count(distinct `oi`.`order_item_id`) AS `item_count`,count(`fu`.`food_unit_id`) AS `food_count`,count((case when (`fu`.`status` = 'READY') then 1 end)) AS `ready_count`,count((case when (`fu`.`status` = 'LOADED') then 1 end)) AS `loaded_count` from ((`orders` `o` left join `order_item` `oi` on((`o`.`order_id` = `oi`.`order_id`))) left join `food_unit` `fu` on((`oi`.`order_item_id` = `fu`.`order_item_id`))) group by `o`.`order_id`,`o`.`table_id`,`o`.`status` */;
/*!50001 SET character_set_client      = @saved_cs_client */;
/*!50001 SET character_set_results     = @saved_cs_results */;
/*!50001 SET collation_connection      = @saved_col_connection */;
/*!50001 DROP VIEW IF EXISTS `v_robot_board`*/;
/*!50001 SET @saved_cs_client          = @@character_set_client */;
/*!50001 SET @saved_cs_results         = @@character_set_results */;
/*!50001 SET @saved_col_connection     = @@collation_connection */;
/*!50001 SET character_set_client      = utf8mb4 */;
/*!50001 SET character_set_results     = utf8mb4 */;
/*!50001 SET collation_connection      = utf8mb4_0900_ai_ci */;
/*!50001 CREATE ALGORITHM=UNDEFINED */
/*!50013 SQL SECURITY INVOKER */
/*!50001 VIEW `v_robot_board` AS select `r`.`robot_id` AS `robot_id`,`r`.`type` AS `type`,`r`.`cook_type` AS `cook_type`,`r`.`state` AS `robot_state`,`r`.`battery_pct` AS `battery_pct`,`r`.`is_charging` AS `is_charging`,`r`.`pose_x` AS `pose_x`,`r`.`pose_y` AS `pose_y`,`r`.`pose_yaw` AS `pose_yaw`,`r`.`last_seen_at` AS `last_seen_at`,`t`.`task_id` AS `task_id`,`t`.`task_type` AS `task_type`,`t`.`state` AS `task_state` from (`robot` `r` left join `task` `t` on((`r`.`robot_id` = `t`.`active_robot_id`))) */;
/*!50001 SET character_set_client      = @saved_cs_client */;
/*!50001 SET character_set_results     = @saved_cs_results */;
/*!50001 SET collation_connection      = @saved_col_connection */;
/*!50001 DROP VIEW IF EXISTS `v_table_board`*/;
/*!50001 SET @saved_cs_client          = @@character_set_client */;
/*!50001 SET @saved_cs_results         = @@character_set_results */;
/*!50001 SET @saved_col_connection     = @@collation_connection */;
/*!50001 SET character_set_client      = utf8mb4 */;
/*!50001 SET character_set_results     = utf8mb4 */;
/*!50001 SET collation_connection      = utf8mb4_0900_ai_ci */;
/*!50001 CREATE ALGORITHM=UNDEFINED */
/*!50013 SQL SECURITY INVOKER */
/*!50001 VIEW `v_table_board` AS select `dt`.`table_id` AS `table_id`,`dt`.`seats` AS `seats`,`dt`.`status` AS `table_status`,`v`.`visit_id` AS `visit_id`,`v`.`party_size` AS `party_size`,`v`.`status` AS `visit_status`,(select count(0) from `orders` `o` where ((`o`.`visit_id` = `v`.`visit_id`) and (`o`.`table_id` = `dt`.`table_id`) and (`o`.`status` not in ('COMPLETED','CANCELED')))) AS `active_order_count` from (`dining_table` `dt` left join `visit` `v` on((`dt`.`table_id` = `v`.`active_table_id`))) */;
/*!50001 SET character_set_client      = @saved_cs_client */;
/*!50001 SET character_set_results     = @saved_cs_results */;
/*!50001 SET collation_connection      = @saved_col_connection */;
/*!40103 SET TIME_ZONE=@OLD_TIME_ZONE */;

/*!40101 SET SQL_MODE=@OLD_SQL_MODE */;
/*!40014 SET FOREIGN_KEY_CHECKS=@OLD_FOREIGN_KEY_CHECKS */;
/*!40014 SET UNIQUE_CHECKS=@OLD_UNIQUE_CHECKS */;
/*!40101 SET CHARACTER_SET_CLIENT=@OLD_CHARACTER_SET_CLIENT */;
/*!40101 SET CHARACTER_SET_RESULTS=@OLD_CHARACTER_SET_RESULTS */;
/*!40101 SET COLLATION_CONNECTION=@OLD_COLLATION_CONNECTION */;
/*!40111 SET SQL_NOTES=@OLD_SQL_NOTES */;

