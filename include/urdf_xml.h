#pragma once

#include <robot.h>

#include <optional>
#include <pugixml.hpp>
#include <string>

namespace urdf {

// Returns the kinematic root <link> node of the <robot> document (a link never referenced as a
// joint child).
pugi::xml_node findRoot(const pugi::xml_document& doc);

// Parses a <link> XML element into a Link, resolving relative geometry paths against urdf_dir.
//
// Args:
//   xml_node: <link> XML element to parse.
//   urdf_dir: Optional base directory used to resolve relative mesh/texture paths.
//
// Returns:
//   ParseResult holding the parsed Link or a diagnostic error.
ParseResult<Link> parseLink(const pugi::xml_node& xml_node, const std::string& urdf_dir = "");
// Parses a <joint> XML element into a Joint, validating required attributes and joint type.
ParseResult<Joint> parseJoint(const pugi::xml_node& xml_node);
// Parses an optional <inertial> XML element into an Inertial value.
ParseResult<std::optional<Inertial>> parseInertial(const pugi::xml_node& xml_node);
// Parses an optional <origin> XML element into an Origin value.
ParseResult<std::optional<Origin>> parseOrigin(const pugi::xml_node& xml_node);
// Parses a <geometry> XML element, resolving relative mesh paths against urdf_dir.
//
// Args:
//   xml_node: <geometry> XML element to parse.
//   urdf_dir: Optional base directory used to resolve relative mesh paths.
//
// Returns:
//   ParseResult holding the parsed Geometry or a diagnostic error.
ParseResult<Geometry> parseGeometry(const pugi::xml_node& xml_node,
                                    const std::string& urdf_dir = "");
// Parses an optional <material> XML element into a Material value.
ParseResult<std::optional<Material>> parseMaterial(const pugi::xml_node& xml_node);

// Serializes a Link into an existing <link> XML node.
void linkToXmlNode(pugi::xml_node& xml_node, const Link& link);
// Serializes a Joint into an existing <joint> XML node.
void jointToXmlNode(pugi::xml_node& xml_node, const Joint& joint);

// Serializes an Inertial into an existing <inertial> XML node.
void inertialToXmlNode(pugi::xml_node& xml_node, const Inertial& inertial);
// Serializes an Origin into an existing <origin> XML node.
void originToXmlNode(pugi::xml_node& xml_node, const Origin& origin);
// Serializes a Geometry into an existing <geometry> XML node.
void geometryToXmlNode(pugi::xml_node& xml_node, const Geometry& geometry);
// Serializes a Material into an existing <material> XML node.
void materialToXmlNode(pugi::xml_node& xml_node, const Material& material);

}  // namespace urdf
