#include "common/sha256.h"
#include "support/test.h"

#include <string>

suite("unit.common.sha256")
{
    test("sha256 matches standard vectors across update boundaries")
    {
        hashing::sha256 empty;
        expect(hashing::to_hex(empty.finish()) ==
               "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");

        hashing::sha256 abc;
        abc.update("a", 1);
        abc.update("bc", 2);
        expect(hashing::to_hex(abc.finish()) ==
               "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

        hashing::sha256 padded;
        const std::string boundary =
            "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        padded.update(boundary.data(), boundary.size());
        expect(hashing::to_hex(padded.finish()) ==
               "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");

        hashing::sha256 million;
        const std::string chunk(1000, 'a');
        for (int i = 0; i < 1000; ++i) million.update(chunk.data(), chunk.size());
        expect(hashing::to_hex(million.finish()) ==
               "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    }
}
