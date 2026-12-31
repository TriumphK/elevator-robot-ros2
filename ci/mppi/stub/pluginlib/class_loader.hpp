#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <stdexcept>
#include <vector>
namespace pluginlib
{
struct PluginlibException : std::runtime_error { using std::runtime_error::runtime_error; };
template<class B> std::map<std::string, std::function<B*()>>& registry() { static std::map<std::string, std::function<B*()>> r; return r; }
template<class B> using UniquePtr = std::unique_ptr<B>;
template<class B> class ClassLoader
{
public:
  ClassLoader(const std::string&, const std::string&) {}
  B* createUnmanagedInstance(const std::string& n) { return get(n)(); }
  std::unique_ptr<B> createUniqueInstance(const std::string& n) { return std::unique_ptr<B>(get(n)()); }
  std::shared_ptr<B> createSharedInstance(const std::string& n) { return std::shared_ptr<B>(get(n)()); }
  bool isClassAvailable(const std::string& n) { return registry<B>().count(n) > 0; }
  std::vector<std::string> getDeclaredClasses() { return {}; }
private:
  std::function<B*()> get(const std::string& n) { auto& r = registry<B>(); auto i = r.find(n); if (i == r.end()) throw PluginlibException("no plugin " + n); return i->second; }
};
}
