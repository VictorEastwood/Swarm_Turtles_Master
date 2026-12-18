#pragma once

#include <sqlite3.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

namespace storage
{
inline int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

class Database
{
public:
  Database(const std::string & path, int flags)
  {
    sqlite3 * raw = nullptr;
    const int rc = sqlite3_open_v2(path.c_str(), &raw, flags, nullptr);
    db_.reset(raw);
    check(rc);
    check(sqlite3_busy_timeout(raw, 2000));
  }

  void check(int rc) const
  {
    if (rc != SQLITE_OK) {throw std::runtime_error(sqlite3_errmsg(db_.get()));}
  }

  void exec(const char * sql)
  {
    check(sqlite3_exec(db_.get(), sql, nullptr, nullptr, nullptr));
  }

  sqlite3 * get() {return db_.get();}

private:
  std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db_{nullptr, sqlite3_close};
};

class Statement
{
public:
  Statement(Database & db, const char * sql) : db_(db)
  {
    sqlite3_stmt * raw = nullptr;
    db.check(sqlite3_prepare_v2(db.get(), sql, -1, &raw, nullptr));
    statement_.reset(raw);
  }
  sqlite3_stmt * get() {return statement_.get();}
  void integer(int column, int64_t n) {db_.check(sqlite3_bind_int64(get(), column, n));}
  void real(int column, double x) {db_.check(sqlite3_bind_double(get(), column, x));}
  void blob(int column, const void * data, size_t bytes)
  {
    db_.check(sqlite3_bind_blob64(get(), column, data, bytes, SQLITE_TRANSIENT));
  }
  bool next()
  {
    const auto code = sqlite3_step(get());
    if (code == SQLITE_ROW) {return true;}
    if (code != SQLITE_DONE) {db_.check(code);}
    db_.check(sqlite3_reset(get()));
    db_.check(sqlite3_clear_bindings(get()));
    return false;
  }
private:
  Database & db_;
  std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)> statement_{nullptr, sqlite3_finalize};
};
}  // namespace storage
